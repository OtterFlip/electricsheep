/*
	AmbientMusic.cpp
	Frame analysis, audio output and the audio thread for the optional
	ambient soundtrack. The music itself lives in AmbientMusicEngine.cpp.
*/

#include "AmbientMusic.h"
#include "AmbientMusicEngine.h"

#include <dlfcn.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

namespace AmbientMusic
{

namespace
{

/*
	Minimal PulseAudio "simple" API, resolved at runtime with dlopen so the
	build does not depend on libpulse-dev. Layouts match <pulse/simple.h>.
*/
struct pa_simple;

struct sPaSampleSpec
{
	int			format;
	uint32_t	rate;
	uint8_t		channels;
};

struct sPaBufferAttr
{
	uint32_t	maxlength, tlength, prebuf, minreq, fragsize;
};

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
const int	kPaSampleFloat32NE = 6;		//	PA_SAMPLE_FLOAT32BE
#else
const int	kPaSampleFloat32NE = 5;		//	PA_SAMPLE_FLOAT32LE
#endif
const int	kPaStreamPlayback = 1;		//	PA_STREAM_PLAYBACK

typedef pa_simple*	(*tPaSimpleNew)( const char *, const char *, int, const char *, const char *,
									 const sPaSampleSpec *, const void *, const sPaBufferAttr *, int * );
typedef int			(*tPaSimpleWrite)( pa_simple *, const void *, size_t, int * );
typedef int			(*tPaSimpleDrain)( pa_simple *, int * );
typedef void		(*tPaSimpleFree)( pa_simple * );

struct sPulse
{
	void			*lib;
	tPaSimpleNew	pNew;
	tPaSimpleWrite	pWrite;
	tPaSimpleDrain	pDrain;
	tPaSimpleFree	pFree;

	sPulse() : lib( NULL ), pNew( NULL ), pWrite( NULL ), pDrain( NULL ), pFree( NULL ) {}

	bool	Load()
	{
		if( lib )
			return true;
		lib = dlopen( "libpulse-simple.so.0", RTLD_NOW | RTLD_LOCAL );
		if( !lib )
			return false;
		pNew = (tPaSimpleNew)dlsym( lib, "pa_simple_new" );
		pWrite = (tPaSimpleWrite)dlsym( lib, "pa_simple_write" );
		pDrain = (tPaSimpleDrain)dlsym( lib, "pa_simple_drain" );
		pFree = (tPaSimpleFree)dlsym( lib, "pa_simple_free" );
		if( !pNew || !pWrite || !pDrain || !pFree )
		{
			dlclose( lib );
			lib = NULL;
			return false;
		}
		return true;
	}
};

/*
	Frame analysis: the picture is reduced to a 64x36 grid of cell averages
	(the same scale the normalisation ranges below were measured at, over a
	few dozen real sheep).
*/
const int	kGridW = 64;
const int	kGridH = 36;
const int	kSub = 3;				//	samples per cell edge
const double kAnalyzeInterval = 0.125;

struct sAnalyzer
{
	std::vector<float>	prevLuma;
	bool				havePrev;
	std::chrono::steady_clock::time_point	lastTime;
	bool				haveTime;
	float				lastMotion;

	sAnalyzer() : prevLuma( kGridW * kGridH, 0.f ), havePrev( false ), haveTime( false ), lastMotion( 0.3f ) {}
};

inline float	Norm( float _v, float _lo, float _hi )
{
	float t = ( _v - _lo ) / ( _hi - _lo );
	return t < 0.f ? 0.f : ( t > 1.f ? 1.f : t );
}

/*
	Global state.
*/
std::mutex			g_StateMutex;		//	toggling / thread lifetime
std::mutex			g_FeatureMutex;		//	g_Features
sFeatures			g_Features;
std::atomic<bool>	g_bWanted( false );
std::atomic<bool>	g_bRunning( false );
std::atomic<bool>	g_bQuitting( false );	//	application exit: fade out fast
std::atomic<float>	g_VolumeDb( 0.f );
std::thread			g_Thread;
sPulse				g_Pulse;
sAnalyzer			g_Analyzer;

void	AudioThread( pa_simple *_pStream )
{
	const int kFrames = 512;
	const float kBlockSec = (float)kFrames / (float)CMusicEngine::kSampleRate;
	std::vector<float> buf( kFrames * 2 );

	uint64_t seed = (uint64_t)std::chrono::steady_clock::now().time_since_epoch().count();
	CMusicEngine engine( seed );
	engine.SetMasterTarget( 1.f, 0.01f );

	//	On/off fades: a 0..1 ramp shaped as sin^2 for a smooth start and end
	//	that reaches true silence, so the thread can stop promptly.
	float ramp = 0.f;

	for( ;; )
	{
		{
			std::lock_guard<std::mutex> lock( g_FeatureMutex );
			engine.SetFeatures( g_Features );
		}
		engine.SetOutputGain( powf( 10.f, g_VolumeDb.load() / 20.f ) );

		bool wanted = g_bWanted.load();
		float fadeSec = wanted ? 3.f : ( g_bQuitting.load() ? 0.25f : 1.2f );
		float from = ramp;
		ramp += ( wanted ? 1.f : -1.f ) * kBlockSec / fadeSec;
		ramp = std::min( 1.f, std::max( 0.f, ramp ) );

		engine.Render( &buf[ 0 ], kFrames );
		for( int i = 0; i < kFrames; i++ )
		{
			float r = from + ( ramp - from ) * (float)i / (float)kFrames;
			float g = sinf( 1.5707963f * r );
			g *= g;
			buf[ 2 * i ] *= g;
			buf[ 2 * i + 1 ] *= g;
		}

		int err = 0;
		if( g_Pulse.pWrite( _pStream, &buf[ 0 ], buf.size() * sizeof( float ), &err ) < 0 )
		{
			fprintf( stderr, "AmbientMusic: audio write failed (%d), stopping\n", err );
			std::lock_guard<std::mutex> lock( g_StateMutex );
			g_bWanted = false;
			g_bRunning = false;
			break;
		}

		if( ramp <= 0.f )
		{
			std::lock_guard<std::mutex> lock( g_StateMutex );
			if( !g_bWanted.load() )
			{
				g_bRunning = false;
				break;
			}
		}
	}

	int err = 0;
	g_Pulse.pDrain( _pStream, &err );
	g_Pulse.pFree( _pStream );
}

}	//	namespace


eToggleResult	Toggle()
{
	std::lock_guard<std::mutex> lock( g_StateMutex );

	if( g_bWanted.load() )
	{
		g_bWanted = false;		//	the thread fades out and exits
		return eTurnedOff;
	}

	if( g_bRunning.load() )
	{
		g_bWanted = true;		//	still fading out: just fade back in
		return eTurnedOn;
	}

	if( g_Thread.joinable() )
		g_Thread.join();

	if( !g_Pulse.Load() )
	{
		fprintf( stderr, "AmbientMusic: could not load libpulse-simple.so.0\n" );
		return eUnavailable;
	}

	sPaSampleSpec spec;
	spec.format = kPaSampleFloat32NE;
	spec.rate = CMusicEngine::kSampleRate;
	spec.channels = 2;

	sPaBufferAttr attr;
	attr.maxlength = (uint32_t)-1;
	attr.tlength = (uint32_t)( CMusicEngine::kSampleRate * 2 * sizeof( float ) / 6 );	//	~170 ms
	attr.prebuf = (uint32_t)-1;
	attr.minreq = (uint32_t)-1;
	attr.fragsize = (uint32_t)-1;

	int err = 0;
	pa_simple *stream = g_Pulse.pNew( NULL, "Electric Sheep", kPaStreamPlayback, NULL, "Ambient music",
									  &spec, NULL, &attr, &err );
	if( !stream )
	{
		fprintf( stderr, "AmbientMusic: could not open audio stream (%d)\n", err );
		return eUnavailable;
	}

	g_Analyzer.havePrev = false;
	g_bWanted = true;
	g_bRunning = true;
	g_Thread = std::thread( AudioThread, stream );
	return eTurnedOn;
}

bool	IsOn()
{
	return g_bWanted.load();
}

float	SetVolumeDb( float _db )
{
	float db = std::min( kMaxVolumeDb, std::max( kMinVolumeDb, _db ) );
	g_VolumeDb = db;
	return db;
}

float	ChangeVolumeDb( float _deltaDb )
{
	return SetVolumeDb( g_VolumeDb.load() + _deltaDb );
}

float	VolumeDb()
{
	return g_VolumeDb.load();
}

void	Shutdown()
{
	{
		std::lock_guard<std::mutex> lock( g_StateMutex );
		g_bQuitting = true;
		g_bWanted = false;
	}
	if( g_Thread.joinable() )
		g_Thread.join();
}

void	AnalyzeFrame( const uint8_t *_pData, uint32_t _width, uint32_t _height, int32_t _stride,
					  const uint8_t *_pData2, uint32_t _width2, uint32_t _height2, int32_t _stride2,
					  float _transition, uint32_t _sheepID )
{
	if( !g_bWanted.load( std::memory_order_relaxed ) || !_pData || _width < kGridW || _height < kGridH )
		return;

	sAnalyzer &a = g_Analyzer;
	std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now();
	double dt = a.haveTime ? std::chrono::duration<double>( t - a.lastTime ).count() : 1.0;
	if( a.haveTime && dt < kAnalyzeInterval )
		return;
	a.lastTime = t;
	a.haveTime = true;

	bool blend = _pData2 && _width2 >= kGridW && _height2 >= kGridH && _transition > 0.f;
	float w2 = blend ? std::min( std::max( _transition, 0.f ), 1.f ) : 0.f;
	float w1 = 1.f - w2;

	static float luma[ kGridW * kGridH ];
	double sumY = 0., sumSat = 0., sumChroma = 0., sumHx = 0., sumHy = 0., sumHmag = 0.;
	const float inv = 1.f / ( 255.f * kSub * kSub );

	for( int gy = 0; gy < kGridH; gy++ )
		for( int gx = 0; gx < kGridW; gx++ )
		{
			float r = 0.f, g = 0.f, b = 0.f;
			for( int sy = 0; sy < kSub; sy++ )
				for( int sx = 0; sx < kSub; sx++ )
				{
					float fx = ( gx + ( sx + 0.5f ) / kSub ) / kGridW;
					float fy = ( gy + ( sy + 0.5f ) / kSub ) / kGridH;
					const uint8_t *p = _pData + (size_t)( fy * _height ) * _stride + (size_t)( fx * _width ) * 4;
					if( blend )
					{
						const uint8_t *q = _pData2 + (size_t)( fy * _height2 ) * _stride2 + (size_t)( fx * _width2 ) * 4;
						r += w1 * p[ 0 ] + w2 * q[ 0 ];
						g += w1 * p[ 1 ] + w2 * q[ 1 ];
						b += w1 * p[ 2 ] + w2 * q[ 2 ];
					}
					else
					{
						r += p[ 0 ];
						g += p[ 1 ];
						b += p[ 2 ];
					}
				}
			r *= inv; g *= inv; b *= inv;

			float y = 0.2126f * r + 0.7152f * g + 0.0722f * b;
			float mx = std::max( r, std::max( g, b ) );
			float mn = std::min( r, std::min( g, b ) );
			float c = mx - mn;
			luma[ gy * kGridW + gx ] = y;
			sumY += y;
			sumChroma += c;
			if( mx > 0.05f )
				sumSat += c / mx;
			float hx = r - 0.5f * g - 0.5f * b;
			float hy = 0.8660254f * ( g - b );
			sumHx += hx;
			sumHy += hy;
			sumHmag += sqrtf( hx * hx + hy * hy );
		}

	const float n = (float)( kGridW * kGridH );
	double detail = 0.;
	for( int gy = 0; gy < kGridH; gy++ )
		for( int gx = 0; gx < kGridW - 1; gx++ )
			detail += fabsf( luma[ gy * kGridW + gx + 1 ] - luma[ gy * kGridW + gx ] );
	double detailV = 0.;
	for( int gy = 0; gy < kGridH - 1; gy++ )
		for( int gx = 0; gx < kGridW; gx++ )
			detailV += fabsf( luma[ ( gy + 1 ) * kGridW + gx ] - luma[ gy * kGridW + gx ] );
	float detailMean = (float)( detail / ( kGridH * ( kGridW - 1 ) ) + detailV / ( ( kGridH - 1 ) * kGridW ) );

	float motion = a.lastMotion;
	if( a.havePrev && dt < 0.5 )
	{
		double m = 0.;
		for( int i = 0; i < kGridW * kGridH; i++ )
			m += fabsf( luma[ i ] - a.prevLuma[ i ] );
		motion = (float)( m / n * ( kAnalyzeInterval / dt ) );	//	per 1/8 s, as calibrated
		a.lastMotion = motion;
	}
	for( int i = 0; i < kGridW * kGridH; i++ )
		a.prevLuma[ i ] = luma[ i ];
	a.havePrev = true;

	sFeatures f;
	f.m_Brightness = Norm( (float)( sumY / n ), 0.10f, 0.52f );
	f.m_Saturation = Norm( (float)( sumSat / n ), 0.20f, 0.70f );
	f.m_Motion = Norm( motion, 0.015f, 0.10f );
	f.m_Detail = Norm( detailMean, 0.04f, 0.13f );

	//	Dominant hue as a vector whose length says how much it dominates.
	float hx = (float)( sumHx / n ), hy = (float)( sumHy / n );
	float hlen = sqrtf( hx * hx + hy * hy );
	float conc = sumHmag > 0. ? hlen / (float)( sumHmag / n ) : 0.f;
	float strength = conc * Norm( (float)( sumChroma / n ), 0.02f, 0.15f );
	if( hlen > 1e-6f )
	{
		f.m_HueX = hx / hlen * strength;
		f.m_HueY = hy / hlen * strength;
	}
	f.m_SheepID = _sheepID;
	f.m_bValid = true;

	std::lock_guard<std::mutex> lock( g_FeatureMutex );
	g_Features = f;
}

/*
	Make sure the audio thread is stopped before static destruction (a
	joinable std::thread would otherwise terminate the process).
*/
namespace
{
struct sShutdownAtExit
{
	~sShutdownAtExit()	{ Shutdown(); }
};
sShutdownAtExit	g_ShutdownAtExit;
}

};
