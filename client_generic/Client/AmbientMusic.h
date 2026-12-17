#ifndef AMBIENTMUSIC_H_INCLUDED
#define AMBIENTMUSIC_H_INCLUDED

#include <stdint.h>

/*
	AmbientMusic.
	Optional generative ambient soundtrack (Linux only, toggled with 'M').

	The music never stops or restarts while it is on: a composer runs
	continuously on its own audio thread and only takes slow-moving hints
	(colour, brightness, motion, detail, current sheep) from the frames that
	are being displayed, so sheep transitions bend the music gradually
	instead of cutting it.

	Audio goes to PulseAudio (or PipeWire's PulseAudio server), loaded at
	runtime, so there is no build-time dependency on it.
*/
namespace AmbientMusic
{
	enum eToggleResult
	{
		eTurnedOn,
		eTurnedOff,
		eUnavailable
	};

	//	Switch the music on (fading in) or off (fading out).
	eToggleResult	Toggle();

	bool	IsOn();

	//	Music volume in dB relative to the default level, independent of the
	//	system volume. Works while the music is off too. Up to +6 dB the sound
	//	is unchanged; above that a look-ahead peak limiter keeps it under the
	//	digital ceiling (transparent to about +9 dB, gentle compression at
	//	+10..+12). Beyond +12 dB it would only get more squashed, not louder.
	const float	kMinVolumeDb = -30.f;
	const float	kMaxVolumeDb = 12.f;
	const float	kVolumeStepDb = 2.f;

	float	SetVolumeDb( float _db );		//	returns the clamped value
	float	ChangeVolumeDb( float _deltaDb );	//	returns the new value
	float	VolumeDb();

	//	Feed a frame that is being displayed. Pixels are 4 bytes each in
	//	R,G,B,A order. _pData2 is the second frame of a transition (or NULL)
	//	and _transition (0..1) is how far the transition has progressed.
	//	Returns immediately when the music is off, and analyses at most a
	//	few frames per second when it is on.
	void	AnalyzeFrame( const uint8_t *_pData, uint32_t _width, uint32_t _height, int32_t _stride,
						  const uint8_t *_pData2, uint32_t _width2, uint32_t _height2, int32_t _stride2,
						  float _transition, uint32_t _sheepID );

	//	Stop the music and release audio resources. Safe to call repeatedly.
	void	Shutdown();
};

#endif
