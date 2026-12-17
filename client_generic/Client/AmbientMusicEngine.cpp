/*
	AmbientMusicEngine.cpp
	Generative ambient music: a composer that never stops, steered by slowly
	smoothed visual hints, rendered by a small synthesiser (pads, bass drone,
	FM bells, air) through a ping-pong delay and a large FDN reverb.

	Smoothness rules that keep transitions free of clashes:
	  * The key (a 7-note diatonic set) only ever moves one note at a time
	    around the circle of fifths. Before each such step a "pivot" chord is
	    played that contains neither the outgoing nor the incoming note, so
	    the two never sound together.
	  * Pad voices are voice-led: notes shared by consecutive chords keep
	    sustaining, the others crossfade slowly. A released note that would
	    sit a semitone from a note of the new chord fades out quickly.
	  * Melody notes avoid pitches a semitone above any chord tone.
	  * Every visual hint is low-pass filtered over seconds (timbre) or tens
	    of seconds (harmony), so a sheep change bends the music gradually.
*/

#include "AmbientMusicEngine.h"

#include <cmath>
#include <vector>
#include <algorithm>

#if defined(__SSE__) || defined(__x86_64__)
#include <xmmintrin.h>
#define AMBIENT_HAVE_SSE 1
#endif

namespace AmbientMusic
{

namespace
{

const float	kSR		= (float)CMusicEngine::kSampleRate;
const float	kPi		= 3.14159265358979f;
const float	kTwoPi	= 6.28318530717959f;
const int	kBlock	= 64;						//	control-rate block, in samples
const float	kControlRate = kSR / kBlock;

const float	kTempo		= 66.f;					//	beats per minute (melody grid)
const float	kTickSec	= 60.f / kTempo / 2.f;	//	eighth note

inline float	Clamp01( float _x )					{ return _x < 0.f ? 0.f : ( _x > 1.f ? 1.f : _x ); }
inline float	Lerp( float _a, float _b, float _t )	{ return _a + ( _b - _a ) * _t; }
inline float	MidiToHz( float _m )				{ return 440.f * powf( 2.f, ( _m - 69.f ) / 12.f ); }
inline float	OnePoleCoef( float _tau, float _rate )	{ return 1.f - expf( -1.f / ( _tau * _rate ) ); }
inline int		Pc( int _midi )						{ return ( ( _midi % 12 ) + 12 ) % 12; }

inline bool	SemitoneApart( int _pcA, int _pcB )
{
	int d = ( ( _pcA - _pcB ) % 12 + 12 ) % 12;
	return d == 1 || d == 11;
}

/*
	Small fast PRNG (xorshift64*).
*/
struct Rng
{
	uint64_t s;
	explicit Rng( uint64_t _seed ) : s( _seed ? _seed : 0x9E3779B97F4A7C15ull ) {}
	uint64_t	Next()	{ s ^= s >> 12; s ^= s << 25; s ^= s >> 27; return s * 0x2545F4914F6CDD1Dull; }
	float	Uni()		{ return (float)( Next() >> 40 ) * ( 1.f / 16777216.f ); }
	float	Range( float _a, float _b )	{ return _a + ( _b - _a ) * Uni(); }
	int		Below( int _n )	{ return _n > 0 ? (int)( Next() % (uint64_t)_n ) : 0; }
	bool	Chance( float _p )	{ return Uni() < _p; }
};

/*
	Band-limited sawtooth (polyBLEP).
*/
inline float	PolyBlep( float _t, float _dt )
{
	if( _t < _dt )			{ _t /= _dt; return _t + _t - _t * _t - 1.f; }
	if( _t > 1.f - _dt )	{ _t = ( _t - 1.f ) / _dt; return _t * _t + _t + _t + 1.f; }
	return 0.f;
}

struct Saw
{
	float ph, inc;
	Saw() : ph( 0.f ), inc( 0.f ) {}
	inline float	Tick()
	{
		float v = 2.f * ph - 1.f - PolyBlep( ph, inc );
		ph += inc;
		if( ph >= 1.f ) ph -= 1.f;
		return v;
	}
};

/*
	State-variable filter (trapezoidal, zero-delay feedback).
*/
struct Svf
{
	float ic1, ic2, a1, a2, a3, k;
	Svf() : ic1( 0.f ), ic2( 0.f ), a1( 0.f ), a2( 0.f ), a3( 0.f ), k( 1.f ) {}
	void	Set( float _fc, float _q )
	{
		_fc = std::min( std::max( _fc, 10.f ), kSR * 0.45f );
		float g = tanf( kPi * _fc / kSR );
		k = 1.f / _q;
		a1 = 1.f / ( 1.f + g * ( g + k ) );
		a2 = g * a1;
		a3 = g * a2;
	}
	inline void	Process( float _v0, float &_lp, float &_bp )
	{
		float v3 = _v0 - ic2;
		float v1 = a1 * ic1 + a2 * v3;
		float v2 = ic2 + a2 * ic1 + a3 * v3;
		ic1 = 2.f * v1 - ic1;
		ic2 = 2.f * v2 - ic2;
		_lp = v2;
		_bp = v1;
	}
	inline float	Lp( float _x )	{ float l, b; Process( _x, l, b ); return l; }
	inline float	Bp( float _x )	{ float l, b; Process( _x, l, b ); return b; }
};

/*
	Slow S-shaped envelope: two cascaded one-pole smoothers.
*/
struct SlowEnv
{
	float a, b, target, coef;
	SlowEnv() : a( 0.f ), b( 0.f ), target( 0.f ), coef( 0.f ) {}
	void	Go( float _target, float _tau )	{ target = _target; coef = OnePoleCoef( _tau * 0.5f, kSR ); }
	inline float	Tick()	{ a += ( target - a ) * coef; b += ( a - b ) * coef; return b; }
	bool	Silent() const	{ return target == 0.f && a < 3e-4f && b < 3e-4f; }
};

/*
	Delay line with fractional (linear) read.
*/
struct DelayLine
{
	std::vector<float> buf;
	int mask, w;
	DelayLine() : mask( 0 ), w( 0 ) {}
	void	Init( int _minSize )
	{
		int n = 1;
		while( n < _minSize ) n <<= 1;
		buf.assign( n, 0.f );
		mask = n - 1;
		w = 0;
	}
	inline void	Write( float _x )	{ buf[ w ] = _x; w = ( w + 1 ) & mask; }
	//	_d samples ago; _d >= 1 (1 = last written sample).
	inline float	Read( float _d ) const
	{
		float rp = (float)w - _d;
		int i0 = (int)floorf( rp );
		float fr = rp - (float)i0;
		float x0 = buf[ i0 & mask ], x1 = buf[ ( i0 + 1 ) & mask ];
		return x0 + ( x1 - x0 ) * fr;
	}
};

struct Allpass
{
	std::vector<float> buf;
	int i;
	float g;
	Allpass() : i( 0 ), g( 0.6f ) {}
	void	Init( int _len, float _g )	{ buf.assign( _len, 0.f ); i = 0; g = _g; }
	inline float	Process( float _x )
	{
		float d = buf[ i ];
		float v = _x + g * d;
		buf[ i ] = v;
		if( ++i >= (int)buf.size() ) i = 0;
		return d - g * v;
	}
};

/*
	8-line feedback delay network reverb with input diffusion, damping
	and slowly modulated delay lengths (avoids metallic ringing).
*/
struct Reverb
{
	DelayLine	pre;
	Allpass		ap[ 4 ];
	DelayLine	line[ 8 ];
	float		len[ 8 ], g[ 8 ], lp[ 8 ], modPh[ 8 ], modInc[ 8 ];
	float		damp;

	void	Init()
	{
		static const int kLens[ 8 ] = { 2909, 3307, 3659, 4007, 4441, 4783, 5197, 5501 };
		static const int kAp[ 4 ] = { 223, 337, 509, 761 };
		pre.Init( 4096 );
		for( int i = 0; i < 4; i++ )
			ap[ i ].Init( kAp[ i ], 0.65f );
		for( int i = 0; i < 8; i++ )
		{
			line[ i ].Init( 8192 );
			len[ i ] = (float)kLens[ i ];
			lp[ i ] = 0.f;
			modPh[ i ] = 0.13f * (float)i;
			modInc[ i ] = ( 0.06f + 0.027f * (float)i ) / kSR;
		}
		damp = 1.f - expf( -kTwoPi * 4200.f / kSR );
		SetT60( 7.f );
	}

	void	SetT60( float _t60 )
	{
		for( int i = 0; i < 8; i++ )
			g[ i ] = powf( 10.f, -3.f * len[ i ] / ( kSR * _t60 ) );
	}

	inline void	Process( float _in, float &_outL, float &_outR )
	{
		float x = pre.Read( 1200.f );	//	25 ms pre-delay
		pre.Write( _in );
		for( int i = 0; i < 4; i++ )
			x = ap[ i ].Process( x );

		float o[ 8 ];
		float sum = 0.f;
		for( int i = 0; i < 8; i++ )
		{
			float d = len[ i ] + 6.f * sinf( kTwoPi * modPh[ i ] );
			modPh[ i ] += modInc[ i ];
			if( modPh[ i ] >= 1.f ) modPh[ i ] -= 1.f;
			float v = line[ i ].Read( d );
			lp[ i ] += ( v - lp[ i ] ) * damp;
			o[ i ] = lp[ i ] * g[ i ];
			sum += o[ i ];
		}

		//	Householder feedback matrix: o - (2/N) * sum(o).
		float f = sum * 0.25f;
		for( int i = 0; i < 8; i++ )
			line[ i ].Write( o[ i ] - f + ( ( i & 1 ) ? -x : x ) * 0.5f );

		_outL = ( o[ 0 ] + o[ 2 ] - o[ 4 ] + o[ 6 ] ) * 0.5f;
		_outR = ( o[ 1 ] - o[ 3 ] + o[ 5 ] + o[ 7 ] ) * 0.5f;
	}
};

/*
	Ping-pong delay with darkened feedback.
*/
struct PingPong
{
	DelayLine	l, r;
	float		time, fb, lpL, lpR, lpCoef;

	void	Init()
	{
		l.Init( 1 << 16 );
		r.Init( 1 << 16 );
		time = 0.75f * 60.f / kTempo * kSR;		//	dotted eighth
		fb = 0.42f;
		lpL = lpR = 0.f;
		lpCoef = 1.f - expf( -kTwoPi * 2800.f / kSR );
	}

	inline void	Process( float _in, float &_outL, float &_outR )
	{
		float dl = l.Read( time ), dr = r.Read( time );
		lpL += ( dl - lpL ) * lpCoef;
		lpR += ( dr - lpR ) * lpCoef;
		l.Write( _in + fb * lpR );
		r.Write( fb * lpL );
		_outL = dl;
		_outR = dr;
	}
};

/*
	Pad (and bass drone) voice: two detuned saws plus a sine, low-passed,
	with a slow S-curve envelope.
*/
struct PadVoice
{
	bool	active, releasing, bass;
	int		midi;
	Saw		s1, s2;
	float	sinPh, sinInc;
	float	gainL, gainR, level;
	SlowEnv	env;
	Svf		filt;
	float	lfoPh, lfoInc;
	int		holdSamples;	//	wait this long before swelling in
	float	pendingAttack;

	PadVoice() : active( false ), releasing( false ), bass( false ), midi( 0 ), sinPh( 0.f ), sinInc( 0.f ),
				 gainL( 0.f ), gainR( 0.f ), level( 0.f ), lfoPh( 0.f ), lfoInc( 0.f ), holdSamples( 0 ), pendingAttack( 0.f ) {}

	void	Start( int _midi, bool _bass, float _pan, float _attack, Rng &_rng, float _delay = 0.f )
	{
		active = true;
		releasing = false;
		bass = _bass;
		midi = _midi;
		float hz = MidiToHz( (float)_midi );
		float detune = _rng.Range( 4.f, 8.f );
		s1.inc = hz * powf( 2.f, detune / 1200.f ) / kSR;
		s2.inc = hz * powf( 2.f, -detune / 1200.f ) / kSR;
		s1.ph = _rng.Uni();
		s2.ph = _rng.Uni();
		sinInc = hz / kSR;
		sinPh = _rng.Uni();
		float p = ( Clamp01( ( _pan + 1.f ) * 0.5f ) ) * kPi * 0.5f;
		gainL = cosf( p );
		gainR = sinf( p );
		level = _bass ? 0.075f : 0.068f * powf( 2.f, -( (float)_midi - 60.f ) / 30.f );
		lfoPh = _rng.Uni();
		lfoInc = _rng.Range( 0.04f, 0.11f ) / kControlRate;
		filt = Svf();
		env = SlowEnv();
		holdSamples = (int)( _delay * kSR );
		pendingAttack = _attack;
		if( holdSamples <= 0 )
			env.Go( 1.f, _attack );
	}

	void	Release( float _tau )
	{
		if( !active )
			return;
		holdSamples = 0;
		//	Never slow down a release that is already faster.
		if( releasing && env.target == 0.f && env.coef >= OnePoleCoef( _tau * 0.5f, kSR ) )
			return;
		releasing = true;
		env.Go( 0.f, _tau );
	}

	//	Control-rate update.
	void	Control( float _cutoff, float _richness )
	{
		(void)_richness;
		if( holdSamples > 0 && !releasing )
		{
			holdSamples -= kBlock;
			if( holdSamples <= 0 )
				env.Go( 1.f, pendingAttack );
		}
		lfoPh += lfoInc;
		if( lfoPh >= 1.f ) lfoPh -= 1.f;
		if( bass )
			filt.Set( _cutoff, 0.6f );
		else
			filt.Set( _cutoff * powf( 2.f, ( (float)midi - 57.f ) / 24.f ) * ( 1.f + 0.28f * sinf( kTwoPi * lfoPh ) ), 0.62f );
	}

	inline void	Tick( float _sawMix, float &_l, float &_r )
	{
		float e = env.Tick();
		float sn = sinf( kTwoPi * sinPh );
		sinPh += sinInc;
		if( sinPh >= 1.f ) sinPh -= 1.f;

		float x;
		if( bass )
		{
			float saw = s1.Tick();
			s2.Tick();
			float h2 = sinf( kTwoPi * ( sinPh * 2.f ) );
			x = sn + 0.22f * h2 + 0.25f * filt.Lp( saw );
		}
		else
		{
			float saw = ( s1.Tick() + s2.Tick() ) * 0.5f;
			x = filt.Lp( saw * _sawMix + sn * ( 1.f - 0.5f * _sawMix ) );
		}

		x *= e * level;
		_l += x * gainL;
		_r += x * gainR;

		if( releasing && holdSamples <= 0 && env.Silent() )
			active = false;
	}
};

/*
	Two-operator FM bell / mallet voice.
*/
struct BellVoice
{
	bool	active;
	int		midi;
	float	cPh, cInc, mPh, mInc;
	float	amp, ampMul, idx, idxMul, att, attInc;
	float	gainL, gainR;

	BellVoice() : active( false ), midi( 0 ), cPh( 0.f ), cInc( 0.f ), mPh( 0.f ), mInc( 0.f ), amp( 0.f ), ampMul( 0.f ),
				  idx( 0.f ), idxMul( 0.f ), att( 0.f ), attInc( 0.f ), gainL( 0.f ), gainR( 0.f ) {}

	void	Start( int _midi, float _vel, int _timbre, float _pan )
	{
		static const float kRatio[ 3 ]	= { 1.f, 2.f, 3.5f };
		static const float kIndex[ 3 ]	= { 1.3f, 1.0f, 0.9f };
		static const float kIdxT60[ 3 ]	= { 0.6f, 0.4f, 0.25f };
		static const float kLenMul[ 3 ]	= { 1.f, 0.9f, 1.25f };

		int t = std::min( std::max( _timbre, 0 ), 2 );
		float hz = MidiToHz( (float)_midi );
		active = true;
		midi = _midi;
		cPh = 0.f;
		mPh = 0.f;
		cInc = hz / kSR;
		mInc = hz * kRatio[ t ] / kSR;
		float t60 = Lerp( 5.f, 2.4f, Clamp01( ( (float)_midi - 60.f ) / 30.f ) ) * kLenMul[ t ];
		amp = 0.09f * _vel;
		ampMul = powf( 10.f, -3.f / ( t60 * kSR ) );
		idx = kIndex[ t ] * ( 0.6f + 0.6f * _vel );
		idxMul = powf( 10.f, -3.f / ( kIdxT60[ t ] * kSR ) );
		att = 0.f;
		attInc = 1.f / ( 0.006f * kSR );
		float p = Clamp01( ( _pan + 1.f ) * 0.5f ) * kPi * 0.5f;
		gainL = cosf( p );
		gainR = sinf( p );
	}

	//	Let the note die away quickly (T60 = _t60 seconds).
	void	Damp( float _t60 )
	{
		float mul = powf( 10.f, -3.f / ( _t60 * kSR ) );
		if( mul < ampMul )
			ampMul = mul;
	}

	inline float	Tick()
	{
		float m = sinf( kTwoPi * mPh );
		float v = sinf( kTwoPi * cPh + idx * m );
		cPh += cInc; if( cPh >= 1.f ) cPh -= 1.f;
		mPh += mInc; if( mPh >= 1.f ) mPh -= 1.f;
		float e = amp * att;
		if( att < 1.f ) { att += attInc; if( att > 1.f ) att = 1.f; }
		amp *= ampMul;
		idx *= idxMul;
		if( amp < 1e-5f )
			active = false;
		return v * e;
	}
};

struct Motif
{
	int		steps[ 8 ];
	int		rhythm[ 8 ];
	int		len;
};

Motif	MakeMotif( uint32_t _seed )
{
	Rng r( 0x51ED270B27A5ull ^ ( (uint64_t)_seed * 2654435761ull ) );
	static const int kSteps[] = { -2, -1, -1, 1, 1, 2, -3, 3, 0, 2, -2, 1 };
	static const int kRhythm[] = { 1, 2, 2, 2, 3, 4, 4, 2 };
	Motif m;
	m.len = 5 + r.Below( 4 );
	for( int i = 0; i < 8; i++ )
	{
		m.steps[ i ] = kSteps[ r.Below( (int)( sizeof( kSteps ) / sizeof( kSteps[ 0 ] ) ) ) ];
		m.rhythm[ i ] = kRhythm[ r.Below( (int)( sizeof( kRhythm ) / sizeof( kRhythm[ 0 ] ) ) ) ];
	}
	return m;
}

struct PendingBell
{
	uint64_t	at;
	int			midi;
	float		vel;
	int			timbre;
	float		pan;
};

const int	kNumPads	= 28;
const int	kNumBass	= 4;
const int	kNumBells	= 20;

}	//	namespace


/*
	Engine state.
*/
struct CMusicEngine::sImpl
{
	Rng			rng;
	sFeatures	in;

	//	Smoothed hints: fast (timbre, density) and slow (harmony, register).
	bool		haveSmoothed;
	float		fBright, fSat, fMotion, fDetail;
	float		sBright, sSat, sMotion, sDetail, sHueX, sHueY;
	float		coefFast, coefSlow, coefHue;

	//	Harmony.
	int			win;			//	diatonic set = { win + 7k mod 12 | k = 0..6 }; win is its Lydian tonic
	int			mode;			//	0 Lydian, 1 Ionian, 2 Mixolydian, 3 Dorian, 4 Aeolian
	int			pendingWin;		//	>= 0 while a pivot chord is sounding
	int			winCooldown;
	int			rootDegree;
	int			rootPc;
	std::vector<int>	chordPcs;
	bool		forbidden[ 12 ];
	bool		started;

	uint64_t	now;			//	samples rendered
	uint64_t	nextChordAt;
	uint64_t	nextTickAt;
	uint64_t	tickSamples;
	int64_t		tick;

	//	Melody.
	bool		inPhrase;
	int			phrasePos, phraseLen;
	int64_t		nextNoteTick, restUntilTick;
	int			bellTimbre;
	int			melPitch;
	Motif		motif;
	uint32_t	motifSheep;
	bool		haveMotif;
	std::vector<PendingBell>	pending;

	//	Voices and effects.
	PadVoice	pads[ kNumPads ];
	PadVoice	bass[ kNumBass ];
	BellVoice	bells[ kNumBells ];
	PingPong	delay;
	Reverb		reverb;
	Svf			airL, airR;
	float		airLfo;
	float		hpXL, hpYL, hpXR, hpYR;

	//	Control-rate derived parameters.
	float		padCutoff, bassCutoff, sawMix, airLevel, bellGain;

	//	Master fade.
	float		masterA, master, masterTarget, masterCoef;

	//	User volume, split in two: up to +6 dB it drives the output soft
	//	clipper (the original sound); anything above that is applied after
	//	it and kept under the ceiling by a look-ahead peak limiter, which does
	//	nothing at all while peaks stay below the ceiling.
	float		userGain, userGainTarget, userGainCoef;
	float		postGain, postGainTarget;

	static const int	kLookahead = 240;		//	5 ms
	static const int	kLimRing = 256;			//	> kLookahead, power of two
	static const int	kDequeRing = 512;		//	> kLookahead + 1, power of two
	float		limBufL[ kLimRing ], limBufR[ kLimRing ];
	int			limPos;
	uint64_t	dqIdx[ kDequeRing ];
	float		dqVal[ kDequeRing ];
	int			dqHead, dqTail;
	uint64_t	limN;
	float		limGain, limAttack, limRelease;

	explicit sImpl( uint64_t _seed ) : rng( _seed )
	{
		haveSmoothed = false;
		fBright = sBright = 0.4f;
		fSat = sSat = 0.4f;
		fMotion = sMotion = 0.3f;
		fDetail = sDetail = 0.4f;
		sHueX = sHueY = 0.f;
		coefFast = OnePoleCoef( 3.f, kControlRate );
		coefSlow = OnePoleCoef( 25.f, kControlRate );
		coefHue = OnePoleCoef( 30.f, kControlRate );

		win = 5;
		mode = 1;
		pendingWin = -1;
		winCooldown = 0;
		rootDegree = 0;
		rootPc = 0;
		for( int i = 0; i < 12; i++ )
			forbidden[ i ] = false;
		started = false;

		now = 0;
		nextChordAt = 0;
		tickSamples = (uint64_t)( kTickSec * kSR );
		nextTickAt = (uint64_t)( 2.f * kSR );	//	first melody tick after 2 s
		tick = 0;

		inPhrase = false;
		phrasePos = phraseLen = 0;
		nextNoteTick = 0;
		restUntilTick = 6;
		bellTimbre = 0;
		melPitch = 72;
		motif = MakeMotif( (uint32_t)rng.Next() );
		motifSheep = 0;
		haveMotif = false;

		delay.Init();
		reverb.Init();
		airLfo = rng.Uni();
		hpXL = hpYL = hpXR = hpYR = 0.f;

		padCutoff = 900.f;
		bassCutoff = 200.f;
		sawMix = 0.4f;
		airLevel = 0.01f;
		bellGain = 1.f;

		masterA = master = 0.f;
		masterTarget = 0.f;
		masterCoef = OnePoleCoef( 1.5f, kSR );

		userGain = userGainTarget = 1.f;
		userGainCoef = OnePoleCoef( 0.08f, kSR );
		postGain = postGainTarget = 1.f;

		for( int i = 0; i < kLimRing; i++ )
			limBufL[ i ] = limBufR[ i ] = 0.f;
		limPos = 0;
		dqHead = dqTail = 0;
		limN = 0;
		limGain = 1.f;
		limAttack = OnePoleCoef( 0.0015f, kSR );
		limRelease = OnePoleCoef( 0.25f, kSR );
	}

	//	Look-ahead peak limiter (stereo-linked, ceiling -1 dBFS). Output is
	//	delayed by kLookahead samples; with no peaks over the ceiling the
	//	gain stays exactly 1 and the signal passes through unchanged.
	inline void	Limit( float _l, float _r, float &_outL, float &_outR )
	{
		const float kCeiling = 0.891f;
		float peak = std::max( fabsf( _l ), fabsf( _r ) );
		float req = peak > kCeiling ? kCeiling / peak : 1.f;

		//	Sliding-window minimum of the required gain over the look-ahead.
		while( dqTail != dqHead && dqVal[ ( dqTail - 1 ) & ( kDequeRing - 1 ) ] >= req )
			dqTail = ( dqTail - 1 ) & ( kDequeRing - 1 );
		dqIdx[ dqTail ] = limN;
		dqVal[ dqTail ] = req;
		dqTail = ( dqTail + 1 ) & ( kDequeRing - 1 );
		while( dqIdx[ dqHead ] + kLookahead < limN )
			dqHead = ( dqHead + 1 ) & ( kDequeRing - 1 );
		float target = dqVal[ dqHead ];
		limN++;

		limGain += ( target - limGain ) * ( target < limGain ? limAttack : limRelease );

		limBufL[ limPos ] = _l;
		limBufR[ limPos ] = _r;
		int rd = ( limPos + kLimRing - kLookahead ) & ( kLimRing - 1 );
		limPos = ( limPos + 1 ) & ( kLimRing - 1 );

		_outL = std::max( -1.f, std::min( 1.f, limBufL[ rd ] * limGain ) );
		_outR = std::max( -1.f, std::min( 1.f, limBufR[ rd ] * limGain ) );
	}

	//	---- Scales and chords ----

	void	ScaleOf( int _win, bool *_inScale ) const
	{
		for( int i = 0; i < 12; i++ )
			_inScale[ i ] = false;
		for( int k = 0; k < 7; k++ )
			_inScale[ ( _win + 7 * k ) % 12 ] = true;
	}

	int		TonicPc() const	{ return ( win + 7 * mode ) % 12; }

	//	Semitone offsets of the 7 scale degrees above the tonic.
	void	DegreeSemis( int *_semis ) const
	{
		int tonic = TonicPc();
		int n = 0;
		for( int k = 0; k < 7; k++ )
			_semis[ n++ ] = ( ( ( win + 7 * k ) % 12 ) - tonic + 12 ) % 12;
		std::sort( _semis, _semis + 7 );
	}

	//	Diatonic chord on _degree, tones ordered by importance
	//	(root, 5th, 3rd, 9th, 7th), skipping tones a minor 9th or tritone
	//	above the root and any forbidden pitch class.
	bool	BuildChord( int _degree, int _nTones, std::vector<int> &_pcs, int &_rootPc ) const
	{
		int semis[ 7 ];
		DegreeSemis( semis );
		int tonic = TonicPc();
		int rootSemi = semis[ _degree ];
		_rootPc = ( tonic + rootSemi ) % 12;
		if( forbidden[ _rootPc ] )
			return false;

		int fifth = ( semis[ ( _degree + 4 ) % 7 ] - rootSemi + 12 ) % 12;
		if( fifth != 7 )
			return false;	//	no diminished chords

		static const int kOrder[ 5 ] = { 0, 4, 2, 8, 6 };
		_pcs.clear();
		for( int i = 0; i < 5 && (int)_pcs.size() < _nTones; i++ )
		{
			int iv = ( semis[ ( _degree + kOrder[ i ] ) % 7 ] - rootSemi + 12 ) % 12;
			if( iv == 1 || iv == 6 )
				continue;
			int pc = ( _rootPc + iv ) % 12;
			if( forbidden[ pc ] )
				continue;
			_pcs.push_back( pc );
		}
		return _pcs.size() >= 2;
	}

	int		ChooseRootDegree( int _nTones )
	{
		static const float kDegreeWeight[ 7 ] = { 1.0f, 0.55f, 0.35f, 0.85f, 0.6f, 0.75f, 0.3f };
		float w[ 7 ];
		float total = 0.f;
		std::vector<int> tmp;
		int rpc;
		for( int d = 0; d < 7; d++ )
		{
			w[ d ] = 0.f;
			if( !BuildChord( d, _nTones, tmp, rpc ) )
				continue;
			int step = ( d - rootDegree + 7 ) % 7;
			float motion = 1.f;
			if( step == 0 )					motion = started ? 0.12f : 1.f;
			else if( step == 3 || step == 4 )	motion = 1.3f;
			else if( step == 2 || step == 5 )	motion = 1.1f;
			w[ d ] = kDegreeWeight[ d ] * motion;

			//	Favour chords that share notes with the current one and avoid
			//	chords whose notes sit a semitone from it: those would need
			//	every voice to clear out before the next can swell in.
			if( started )
			{
				int common = 0, rubs = 0;
				for( size_t a = 0; a < tmp.size(); a++ )
					for( size_t b = 0; b < chordPcs.size(); b++ )
					{
						if( tmp[ a ] == chordPcs[ b ] ) common++;
						else if( SemitoneApart( tmp[ a ], chordPcs[ b ] ) ) rubs++;
					}
				w[ d ] *= ( 0.15f + 0.6f * (float)common ) / ( 1.f + 0.8f * (float)rubs );
			}
			if( !started && d != 0 )
				w[ d ] *= 0.05f;			//	open on the tonic
			total += w[ d ];
		}
		if( total <= 0.f )
			return -1;
		float r = rng.Uni() * total;
		for( int d = 0; d < 7; d++ )
		{
			r -= w[ d ];
			if( r <= 0.f && w[ d ] > 0.f )
				return d;
		}
		for( int d = 6; d >= 0; d-- )
			if( w[ d ] > 0.f )
				return d;
		return -1;
	}

	//	---- Hints ----

	void	SmoothHints()
	{
		if( in.m_bValid && !haveSmoothed )
		{
			fBright = sBright = in.m_Brightness;
			fSat = sSat = in.m_Saturation;
			fMotion = sMotion = in.m_Motion;
			fDetail = sDetail = in.m_Detail;
			sHueX = in.m_HueX;
			sHueY = in.m_HueY;
			haveSmoothed = true;
		}
		if( !in.m_bValid )
			return;

		fBright += ( in.m_Brightness - fBright ) * coefFast;
		fSat += ( in.m_Saturation - fSat ) * coefFast;
		fMotion += ( in.m_Motion - fMotion ) * coefFast;
		fDetail += ( in.m_Detail - fDetail ) * coefFast;
		sBright += ( in.m_Brightness - sBright ) * coefSlow;
		sSat += ( in.m_Saturation - sSat ) * coefSlow;
		sMotion += ( in.m_Motion - sMotion ) * coefSlow;
		sDetail += ( in.m_Detail - sDetail ) * coefSlow;
		sHueX += ( in.m_HueX - sHueX ) * coefHue;
		sHueY += ( in.m_HueY - sHueY ) * coefHue;

		if( in.m_SheepID != 0 && ( !haveMotif || in.m_SheepID != motifSheep ) )
		{
			motifSheep = in.m_SheepID;
			haveMotif = true;
			//	Takes effect at the next phrase boundary.
		}
	}

	//	Position of a diatonic set on the circle of fifths. Neighbouring
	//	positions differ by exactly one note (win +/- 7 semitones).
	static int	FifthsPos( int _win )	{ return ( 7 * _win ) % 12; }

	//	Where the dominant hue points on the circle of fifths (same units as
	//	FifthsPos), or -1 if the picture has no clearly dominant colour.
	float	HueWindow() const
	{
		float conf = sqrtf( sHueX * sHueX + sHueY * sHueY );
		if( conf < 0.12f )
			return -1.f;
		float a = atan2f( sHueY, sHueX );
		if( a < 0.f ) a += kTwoPi;
		float w = a / kTwoPi * 12.f + 11.f;	//	red -> C major (F..B window)
		w = fmodf( w, 12.f );
		return w;
	}

	//	---- Composition ----

	float	ReleaseTauFor( int _midi ) const
	{
		int pc = Pc( _midi );
		if( forbidden[ pc ] )
			return 0.8f;
		for( size_t i = 0; i < chordPcs.size(); i++ )
			if( SemitoneApart( pc, chordPcs[ i ] ) )
				return 0.7f;
		return 4.2f;
	}

	//	Unison, semitone or minor ninth: intervals the voicing avoids.
	static bool	Rubs( int _a, int _b )
	{
		int d = std::abs( _a - _b );
		return d == 0 || d == 1 || d == 13;
	}

	int		NearestWithPc( int _pc, int _from, int _lo, int _hi ) const
	{
		int best = -1, bestD = 1000;
		for( int m = _lo; m <= _hi; m++ )
		{
			if( Pc( m ) != _pc )
				continue;
			int d = std::abs( m - _from );
			if( d < bestD ) { bestD = d; best = m; }
		}
		return best;
	}

	void	LeadPads( int _nVoices )
	{
		float c = 50.f + 12.f * sBright;
		int lo = (int)( c - 9.f ), hi = (int)( c + 10.f );

		std::vector<int> targets;
		for( int i = 0; i < _nVoices; i++ )
			targets.push_back( chordPcs[ i % chordPcs.size() ] );

		std::vector<int> cur;
		for( int i = 0; i < kNumPads; i++ )
			if( pads[ i ].active && !pads[ i ].releasing )
				cur.push_back( i );

		int K = (int)targets.size();
		std::vector<int> pitch( K, -1 ), from( K, -1 );
		std::vector<bool> used( cur.size(), false );

		//	Greedy minimal-movement matching of current voices to targets.
		for( ;; )
		{
			int bestT = -1, bestV = -1, bestP = -1, bestCost = 1000;
			for( int t = 0; t < K; t++ )
			{
				if( pitch[ t ] >= 0 )
					continue;
				for( size_t v = 0; v < cur.size(); v++ )
				{
					if( used[ v ] )
						continue;
					int p = NearestWithPc( targets[ t ], pads[ cur[ v ] ].midi, lo, hi );
					if( p < 0 )
						continue;
					int cost = std::abs( p - pads[ cur[ v ] ].midi );
					if( cost < bestCost ) { bestCost = cost; bestT = t; bestV = (int)v; bestP = p; }
				}
			}
			if( bestT < 0 || bestCost > 7 )
				break;
			pitch[ bestT ] = bestP;
			from[ bestT ] = cur[ bestV ];
			used[ bestV ] = true;
		}

		//	New voices: spread them out (root prefers the low end).
		for( int t = 0; t < K; t++ )
		{
			if( pitch[ t ] >= 0 )
				continue;
			int best = -1;
			float bestScore = -1e9f;
			for( int m = lo; m <= hi; m++ )
			{
				if( Pc( m ) != targets[ t ] )
					continue;
				float minD = 24.f;
				for( int u = 0; u < K; u++ )
					if( pitch[ u ] >= 0 )
						minD = std::min( minD, (float)std::abs( pitch[ u ] - m ) );
				float score = minD + rng.Range( 0.f, 1.5f );
				if( t == 0 && targets[ t ] == rootPc )
					score -= 0.4f * (float)( m - lo );
				if( score > bestScore ) { bestScore = score; best = m; }
			}
			pitch[ t ] = best;
		}

		//	Remove unisons and semitone / minor-ninth rubs between voices
		//	(e.g. root vs major 7th, minor 3rd vs 9th): move the less
		//	important voice to an octave that clashes with nothing, or
		//	drop it.
		for( int pass = 0; pass < 2 * K; pass++ )
		{
			int victim = -1;
			for( int a = 0; a < K && victim < 0; a++ )
				for( int b = a + 1; b < K; b++ )
					if( pitch[ a ] >= 0 && pitch[ b ] >= 0 && Rubs( pitch[ a ], pitch[ b ] ) )
					{
						victim = b;		//	targets are in order of importance
						break;
					}
			if( victim < 0 )
				break;

			int best = -1, bestD = 1000;
			for( int m = lo - 5; m <= hi + 5; m++ )
			{
				if( Pc( m ) != targets[ victim ] )
					continue;
				bool ok = true;
				for( int u = 0; u < K; u++ )
					if( u != victim && pitch[ u ] >= 0 && Rubs( m, pitch[ u ] ) )
						ok = false;
				int d = std::abs( m - pitch[ victim ] );
				if( ok && d < bestD ) { bestD = d; best = m; }
			}
			pitch[ victim ] = best;		//	-1 drops it
		}

		//	Apply: common tones keep sustaining; everything else is released
		//	first, so that new notes can see which tails they must wait for.
		std::vector<bool> keep( kNumPads, false );
		std::vector<bool> isNew( K, false );
		for( int t = 0; t < K; t++ )
		{
			if( pitch[ t ] < 0 )
				continue;
			if( from[ t ] >= 0 && pads[ from[ t ] ].midi == pitch[ t ] )
				keep[ from[ t ] ] = true;
			else
				isNew[ t ] = true;
		}
		for( size_t v = 0; v < cur.size(); v++ )
			if( !keep[ cur[ v ] ] && pads[ cur[ v ] ].active && !pads[ cur[ v ] ].releasing )
				pads[ cur[ v ] ].Release( ReleaseTauFor( pads[ cur[ v ] ].midi ) );

		//	Hurry along older tails that would rub against the new chord.
		for( int i = 0; i < kNumPads; i++ )
			if( pads[ i ].active && pads[ i ].releasing )
				pads[ i ].Release( ReleaseTauFor( pads[ i ].midi ) );

		for( int t = 0; t < K; t++ )
			if( isNew[ t ] )
				StartPad( pitch[ t ], c );
	}

	void	StartPad( int _midi, float _center )
	{
		int slot = -1;
		for( int i = 0; i < kNumPads; i++ )
			if( !pads[ i ].active ) { slot = i; break; }
		if( slot < 0 )
		{
			//	Steal the quietest releasing voice.
			float quietest = 1e9f;
			for( int i = 0; i < kNumPads; i++ )
				if( pads[ i ].releasing && pads[ i ].env.b < quietest ) { quietest = pads[ i ].env.b; slot = i; }
			if( slot < 0 )
				return;
		}
		float pan = std::max( -0.8f, std::min( 0.8f, ( (float)_midi - _center ) / 14.f + rng.Range( -0.3f, 0.3f ) ) );
		float attack = Lerp( 5.5f, 3.f, sMotion );

		//	If a fading note would rub against this one, let it clear first
		//	and then swell in a little faster to fill the gap.
		float delay = RubDelay( _midi, &pads[ slot ] );
		if( delay > 0.f )
			attack = std::min( attack, 2.2f );
		pads[ slot ].Start( _midi, false, pan, attack, rng, delay );
	}

	//	Delay before a new note at _midi may swell in, so that it does not
	//	rub against a tail that is still fading.
	float	RubDelay( int _midi, const PadVoice *_pSkip ) const
	{
		const PadVoice *groups[ 2 ] = { pads, bass };
		const int counts[ 2 ] = { kNumPads, kNumBass };
		for( int g = 0; g < 2; g++ )
			for( int i = 0; i < counts[ g ]; i++ )
			{
				const PadVoice &v = groups[ g ][ i ];
				if( &v == _pSkip || !v.active || !v.releasing || v.env.b < 0.02f )
					continue;
				int d = std::abs( v.midi - _midi );
				if( d == 1 || d == 13 || d == 25 )
					return 1.2f;
			}
		return 0.f;
	}

	//	Choose the bass note for the new chord and release the old one.
	//	Returns the note to start, or -1 if the current one carries on.
	int		ChooseBass()
	{
		int pc = rootPc;
		int tonic = TonicPc();
		if( sMotion < 0.4f && rng.Chance( 0.45f ) && !forbidden[ tonic ] )
		{
			bool clash = false;
			for( size_t i = 0; i < chordPcs.size(); i++ )
				if( SemitoneApart( tonic, chordPcs[ i ] ) )
					clash = true;
			if( !clash )
				pc = tonic;		//	pedal
		}
		int midi = 33 + ( ( pc - 9 ) + 12 ) % 12;	//	A1 .. G#2

		for( int i = 0; i < kNumBass; i++ )
			if( bass[ i ].active && !bass[ i ].releasing && bass[ i ].midi == midi )
				return -1;

		for( int i = 0; i < kNumBass; i++ )
			if( bass[ i ].active && !bass[ i ].releasing )
			{
				int opc = Pc( bass[ i ].midi );
				bool rub = forbidden[ opc ] || SemitoneApart( opc, pc );
				for( size_t c = 0; c < chordPcs.size() && !rub; c++ )
					rub = SemitoneApart( opc, chordPcs[ c ] );
				bass[ i ].Release( rub ? 0.7f : 3.f );
			}
		return midi;
	}

	void	StartBass( int _midi )
	{
		int slot = -1;
		float quietest = 1e9f;
		for( int i = 0; i < kNumBass; i++ )
		{
			if( !bass[ i ].active ) { slot = i; break; }
			if( bass[ i ].env.b < quietest ) { quietest = bass[ i ].env.b; slot = i; }
		}
		bass[ slot ].Start( _midi, true, 0.f, 4.f, rng, RubDelay( _midi, &bass[ slot ] ) );
	}

	void	NextChord()
	{
		bool inScale[ 12 ];

		//	Key: complete a pending one-note modulation, or start one.
		for( int i = 0; i < 12; i++ )
			forbidden[ i ] = false;
		if( pendingWin >= 0 )
		{
			win = pendingWin;
			pendingWin = -1;
			winCooldown = 2;
		}
		else if( winCooldown > 0 )
		{
			winCooldown--;
		}
		else
		{
			float hw = HueWindow();
			if( hw >= 0.f )
			{
				float d = hw - (float)FifthsPos( win );
				while( d > 6.f ) d -= 12.f;
				while( d < -6.f ) d += 12.f;
				if( fabsf( d ) > 0.8f )
				{
					pendingWin = ( win + ( d > 0.f ? 7 : 5 ) ) % 12;	//	one fifth: one note changes
					bool oldS[ 12 ], newS[ 12 ];
					ScaleOf( win, oldS );
					ScaleOf( pendingWin, newS );
					for( int i = 0; i < 12; i++ )
						forbidden[ i ] = oldS[ i ] != newS[ i ];
				}
			}
		}

		//	Mode: brighter pictures lean Lydian / Ionian, darker Dorian / Aeolian.
		float modeCont = Lerp( 4.2f, -0.2f, Clamp01( 0.65f * sBright + 0.35f * sSat ) );
		modeCont = std::max( 0.f, std::min( 4.f, modeCont ) );
		if( fabsf( modeCont - (float)mode ) > 0.75f )
			mode += modeCont > (float)mode ? 1 : -1;
		ScaleOf( win, inScale );
		if( forbidden[ TonicPc() ] )
		{
			//	Keep the pivot chord's tonic inside both keys.
			for( int m = 0; m < 5; m++ )
				if( !forbidden[ ( win + 7 * m ) % 12 ] && std::abs( m - mode ) <= 1 ) { mode = m; break; }
		}

		int nTones = 3 + (int)lroundf( 2.f * Clamp01( 0.6f * sSat + 0.4f * sDetail ) );
		int d = ChooseRootDegree( nTones );
		if( d < 0 )
		{
			//	Should not happen; abandon the modulation and retry plainly.
			pendingWin = -1;
			for( int i = 0; i < 12; i++ )
				forbidden[ i ] = false;
			d = ChooseRootDegree( nTones );
			if( d < 0 )
				d = 0;
		}
		BuildChord( d, nTones, chordPcs, rootPc );
		rootDegree = d;
		started = true;

		int bassMidi = ChooseBass();
		LeadPads( nTones );
		if( bassMidi >= 0 )
			StartBass( bassMidi );

		//	Damp ringing bells that would rub against the new chord.
		for( int i = 0; i < kNumBells; i++ )
		{
			if( !bells[ i ].active )
				continue;
			int pc = Pc( bells[ i ].midi );
			bool rub = forbidden[ pc ];
			for( size_t c = 0; c < chordPcs.size() && !rub; c++ )
				rub = ( pc - chordPcs[ c ] + 12 ) % 12 == 1;
			if( rub )
				bells[ i ].Damp( 0.6f );
		}
		for( size_t i = 0; i < pending.size(); )
		{
			int pc = Pc( pending[ i ].midi );
			bool rub = forbidden[ pc ];
			for( size_t c = 0; c < chordPcs.size() && !rub; c++ )
				rub = ( pc - chordPcs[ c ] + 12 ) % 12 == 1;
			if( rub ) { pending[ i ] = pending.back(); pending.pop_back(); }
			else i++;
		}

		float secs = Lerp( 17.f, 9.f, sMotion ) * rng.Range( 0.85f, 1.2f );
		nextChordAt = now + (uint64_t)( secs * kSR );
	}

	//	Pitches the melody may use right now, ascending.
	void	MelodyPitches( std::vector<int> &_out, int &_lo, int &_hi ) const
	{
		bool inScale[ 12 ];
		ScaleOf( win, inScale );
		bool avoid[ 12 ];
		for( int i = 0; i < 12; i++ )
			avoid[ i ] = !inScale[ i ] || forbidden[ i ];
		for( size_t i = 0; i < chordPcs.size(); i++ )
			avoid[ ( chordPcs[ i ] + 1 ) % 12 ] = true;

		float c = 69.f + 8.f * fBright;
		_lo = (int)( c - 7.f );
		_hi = (int)( c + 9.f );
		_out.clear();
		for( int m = _lo; m <= _hi; m++ )
			if( !avoid[ Pc( m ) ] )
				_out.push_back( m );
	}

	bool	IsChordTone( int _midi ) const
	{
		for( size_t i = 0; i < chordPcs.size(); i++ )
			if( chordPcs[ i ] == Pc( _midi ) )
				return true;
		return false;
	}

	void	MelodyTick()
	{
		float density = Clamp01( 0.6f * fMotion + 0.4f * fDetail );

		if( !inPhrase )
		{
			if( tick < restUntilTick )
				return;
			inPhrase = true;
			phrasePos = 0;
			if( haveMotif )
			{
				motif = MakeMotif( motifSheep ^ (uint32_t)rng.Below( 3 ) );	//	a few variants per sheep
			}
			phraseLen = std::min( 8, 3 + rng.Below( 3 + (int)( 4.f * density ) ) );
			nextNoteTick = tick;
			float r = rng.Uni();
			float satFav = fSat;
			bellTimbre = r < 0.25f + 0.5f * satFav ? 2 : ( r < 0.75f + 0.15f * satFav ? 0 : 1 );
		}

		if( tick < nextNoteTick )
			return;

		std::vector<int> allowed;
		int lo, hi;
		MelodyPitches( allowed, lo, hi );
		if( allowed.empty() )
			return;

		int idx;
		if( phrasePos == 0 )
		{
			//	Begin on a chord tone near the middle of the range.
			std::vector<int> ct;
			for( size_t i = 0; i < allowed.size(); i++ )
				if( IsChordTone( allowed[ i ] ) && std::abs( allowed[ i ] - ( lo + hi ) / 2 ) <= 6 )
					ct.push_back( (int)i );
			idx = ct.empty() ? (int)allowed.size() / 2 : ct[ rng.Below( (int)ct.size() ) ];
		}
		else
		{
			idx = 0;
			int bestD = 1000;
			for( size_t i = 0; i < allowed.size(); i++ )
			{
				int d = std::abs( allowed[ i ] - melPitch );
				if( d < bestD ) { bestD = d; idx = (int)i; }
			}
			int step = motif.steps[ phrasePos % motif.len ];
			if( rng.Chance( 0.25f ) )
				step = rng.Below( 5 ) - 2;
			idx += step;
			int n = (int)allowed.size();
			if( idx < 0 ) idx = -idx;
			if( idx >= n ) idx = 2 * ( n - 1 ) - idx;
			idx = std::max( 0, std::min( n - 1, idx ) );

			if( phrasePos == phraseLen - 1 && !IsChordTone( allowed[ idx ] ) )
			{
				//	End the phrase on a chord tone.
				for( int k = 1; k < n; k++ )
				{
					if( idx - k >= 0 && IsChordTone( allowed[ idx - k ] ) ) { idx -= k; break; }
					if( idx + k < n && IsChordTone( allowed[ idx + k ] ) ) { idx += k; break; }
				}
			}
		}

		int pitch = allowed[ idx ];
		melPitch = pitch;

		bool rest = phrasePos > 0 && phrasePos < phraseLen - 1 && rng.Chance( 0.12f );
		if( !rest )
		{
			float contour = sinf( kPi * ( (float)phrasePos + 0.5f ) / (float)phraseLen );
			float vel = Clamp01( ( 0.5f + 0.3f * contour + rng.Range( -0.08f, 0.08f ) ) * bellGain );
			float pan = rng.Range( -0.55f, 0.55f );
			uint64_t at = now + (uint64_t)( rng.Range( 0.f, 0.03f ) * kSR );
			PendingBell pb = { at, pitch, vel, bellTimbre, pan };
			pending.push_back( pb );
			if( fBright > 0.55f && rng.Chance( 0.2f ) )
			{
				PendingBell sh = { at + (uint64_t)( 0.02f * kSR ), pitch + 12, vel * 0.3f, 2, -pan };
				pending.push_back( sh );
			}
		}

		int dur = motif.rhythm[ phrasePos % motif.len ];
		if( density < 0.35f )
			dur *= 2;
		nextNoteTick = tick + dur;

		if( ++phrasePos >= phraseLen )
		{
			inPhrase = false;
			restUntilTick = tick + dur + (int64_t)( Lerp( 22.f, 5.f, density ) * rng.Range( 0.7f, 1.4f ) );
		}
	}

	void	TriggerDueBells()
	{
		for( size_t i = 0; i < pending.size(); )
		{
			if( pending[ i ].at > now )
			{
				i++;
				continue;
			}
			int slot = -1;
			float quietest = 1e9f;
			for( int b = 0; b < kNumBells; b++ )
			{
				if( !bells[ b ].active ) { slot = b; break; }
				if( bells[ b ].amp < quietest ) { quietest = bells[ b ].amp; slot = b; }
			}
			bells[ slot ].Start( pending[ i ].midi, pending[ i ].vel, pending[ i ].timbre, pending[ i ].pan );
			pending[ i ] = pending.back();
			pending.pop_back();
		}
	}

	//	---- Control rate ----

	void	Control()
	{
		SmoothHints();

		if( now >= nextChordAt )
			NextChord();

		while( now >= nextTickAt )
		{
			MelodyTick();
			tick++;
			nextTickAt += tickSamples;
		}
		TriggerDueBells();

		padCutoff = 560.f * powf( 2.f, 2.4f * fBright );
		bassCutoff = 170.f + 80.f * fBright;
		sawMix = 0.25f + 0.45f * fSat;
		airLfo += 0.045f / kControlRate;
		if( airLfo >= 1.f ) airLfo -= 1.f;
		airLevel = ( 0.004f + 0.018f * fDetail ) * ( 0.6f + 0.4f * sinf( kTwoPi * airLfo ) );
		float airFc = 2600.f + 2600.f * fBright + 600.f * sinf( kTwoPi * airLfo * 0.7f );
		airL.Set( airFc, 1.4f );
		airR.Set( airFc * 1.07f, 1.4f );
		bellGain = 0.8f + 0.4f * fBright;

		if( ( now / kBlock ) % 32 == 0 )
			reverb.SetT60( Lerp( 8.5f, 5.5f, sMotion ) );

		for( int i = 0; i < kNumPads; i++ )
			if( pads[ i ].active )
				pads[ i ].Control( padCutoff, sawMix );
		for( int i = 0; i < kNumBass; i++ )
			if( bass[ i ].active )
				bass[ i ].Control( bassCutoff, 0.f );
	}

	void	Render( float *_out, int _frames )
	{
#ifdef AMBIENT_HAVE_SSE
		unsigned int csr = _mm_getcsr();
		_mm_setcsr( csr | 0x8040 );		//	flush-to-zero + denormals-are-zero
#endif
		int done = 0;
		while( done < _frames )
		{
			if( now % kBlock == 0 )
				Control();
			int n = std::min( _frames - done, kBlock - (int)( now % kBlock ) );

			for( int s = 0; s < n; s++ )
			{
				float padL = 0.f, padR = 0.f, bassL = 0.f, bassR = 0.f, bellL = 0.f, bellR = 0.f;

				for( int i = 0; i < kNumPads; i++ )
					if( pads[ i ].active )
						pads[ i ].Tick( sawMix, padL, padR );
				for( int i = 0; i < kNumBass; i++ )
					if( bass[ i ].active )
						bass[ i ].Tick( 0.f, bassL, bassR );
				for( int i = 0; i < kNumBells; i++ )
					if( bells[ i ].active )
					{
						float v = bells[ i ].Tick();
						bellL += v * bells[ i ].gainL;
						bellR += v * bells[ i ].gainR;
					}

				float nl = rng.Uni() * 2.f - 1.f, nr = rng.Uni() * 2.f - 1.f;
				float airSL = airL.Bp( nl ) * airLevel, airSR = airR.Bp( nr ) * airLevel;

				float dL, dR;
				delay.Process( ( bellL + bellR ) * 0.5f * 0.38f, dL, dR );

				float revIn = 0.45f * ( padL + padR ) + 0.12f * ( bassL + bassR ) + 0.6f * ( bellL + bellR )
							+ 0.5f * ( dL + dR ) + 0.5f * ( airSL + airSR );
				float rL, rR;
				reverb.Process( revIn * 0.5f, rL, rR );

				float L = padL + bassL + bellL * 0.8f + dL * 0.7f + airSL + rL * 0.85f;
				float R = padR + bassR + bellR * 0.8f + dR * 0.7f + airSR + rR * 0.85f;

				//	DC blocker.
				hpYL = L - hpXL + 0.9974f * hpYL; hpXL = L;
				hpYR = R - hpXR + 0.9974f * hpYR; hpXR = R;

				masterA += ( masterTarget - masterA ) * masterCoef;
				master += ( masterA - master ) * masterCoef;

				userGain += ( userGainTarget - userGain ) * userGainCoef;
				postGain += ( postGainTarget - postGain ) * userGainCoef;

				const float kOutputGain = 1.6f;
				float yl = tanhf( hpYL * master * kOutputGain * userGain ) * postGain;
				float yr = tanhf( hpYR * master * kOutputGain * userGain ) * postGain;
				Limit( yl, yr, _out[ 2 * ( done + s ) ], _out[ 2 * ( done + s ) + 1 ] );
				now++;
			}
			done += n;
		}
#ifdef AMBIENT_HAVE_SSE
		_mm_setcsr( csr );
#endif
	}
};


CMusicEngine::CMusicEngine( uint64_t _seed ) : m_pImpl( new sImpl( _seed ) )
{
}

CMusicEngine::~CMusicEngine()
{
	delete m_pImpl;
}

void	CMusicEngine::SetFeatures( const sFeatures &_features )
{
	m_pImpl->in = _features;
}

void	CMusicEngine::SetMasterTarget( float _target, float _seconds )
{
	m_pImpl->masterTarget = _target;
	m_pImpl->masterCoef = OnePoleCoef( std::max( _seconds, 0.01f ) * 0.5f, kSR );
}

void	CMusicEngine::SetOutputGain( float _gain )
{
	//	Up to +6 dB into the soft clipper (unchanged sound); the rest after it.
	const float kPreMax = 1.9952623f;
	float g = std::max( _gain, 1e-6f );
	float pre = std::min( g, kPreMax );
	m_pImpl->userGainTarget = pre;
	m_pImpl->postGainTarget = g / pre;
}

float	CMusicEngine::MasterLevel() const
{
	return m_pImpl->master;
}

void	CMusicEngine::Render( float *_pOut, int _frames )
{
	m_pImpl->Render( _pOut, _frames );
}

};
