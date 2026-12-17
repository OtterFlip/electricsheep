#ifndef AMBIENTMUSICENGINE_H_INCLUDED
#define AMBIENTMUSICENGINE_H_INCLUDED

#include <stdint.h>

/*
	Generative ambient music engine: composer + synthesiser + effects.
	Pure DSP with no platform dependencies; AmbientMusic.cpp drives it
	from an audio thread.
*/
namespace AmbientMusic
{
	//	Visual hints, each normalised to 0..1.
	struct sFeatures
	{
		float	m_Brightness;	//	overall luminance
		float	m_Saturation;	//	colourfulness
		float	m_Motion;		//	frame-to-frame change
		float	m_Detail;		//	fine structure / edges
		float	m_HueX;			//	dominant hue as a vector, length =
		float	m_HueY;			//	how dominant that hue is (0..1)
		uint32_t m_SheepID;
		bool	m_bValid;

		sFeatures() : m_Brightness(0.4f), m_Saturation(0.4f), m_Motion(0.3f), m_Detail(0.4f),
					  m_HueX(0.f), m_HueY(0.f), m_SheepID(0), m_bValid(false) {}
	};

	class CMusicEngine
	{
		struct sImpl;
		sImpl	*m_pImpl;

		CMusicEngine( const CMusicEngine & );
		CMusicEngine &operator=( const CMusicEngine & );

	public:
		static const int kSampleRate = 48000;

		explicit CMusicEngine( uint64_t _seed );
		~CMusicEngine();

		//	Latest visual hints; the engine smooths them itself.
		void	SetFeatures( const sFeatures &_features );

		//	Master level target (0 = silent, 1 = full); approached smoothly
		//	over _seconds.
		void	SetMasterTarget( float _target, float _seconds );
		float	MasterLevel() const;

		//	User volume as a linear gain (1 = default), applied before the
		//	output soft limiter and smoothed so changes do not click.
		void	SetOutputGain( float _gain );

		//	Render interleaved stereo float samples.
		void	Render( float *_pOut, int _frames );
	};
};

#endif
