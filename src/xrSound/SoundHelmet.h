#pragma once
// [GOYU] snd_helmet: what the game sounds like from inside a gas mask or a sealed helmet.
//
// Six four-band equalizers in series (two shelves, two peaks), the curve of IMSC by SELEVON's helmet filter, computed
// the way OpenAL Soft's EQ effect computes it. IMSC reaches it with OpenAL effect slots; here it runs on the samples
// instead, so that the Steam Audio mix (steam_audio_mixer.cpp) and the sounds OpenAL plays itself
// (SoundRender_TargetA.cpp) get the same curve. Music and the intro are left alone. 0 = off, and nothing is computed.
#include <cmath>
#include <emmintrin.h>

XRSOUND_API extern float psSoundHelmet; // 0..1, the amount wanted; each filter fades to it
XRSOUND_API extern float psSoundHelmetVolume; // the level of the filtered sound

class CSoundHelmetFilter
{
	static constexpr int kRate = 44100; // every source is resampled to it (SoundRender_Source_loader.cpp)
	static constexpr int kSections = 24;
	static constexpr int kChunk = 256;
	static constexpr float kFadeSeconds = 0.3f;

	struct Section
	{
		float b0, b1, b2, a1, a2;
	};
	struct Table
	{
		Section s[kSections];
		float gain;

		enum Type { LowShelf, Peak, HighShelf };

		static Section Make(Type type, double hz, double octaves, double db)
		{
			const double pi = 3.14159265358979323846;
			const double w = 2.0 * pi * hz / kRate, sn = std::sin(w), cs = std::cos(w);
			const double g = std::sqrt(std::pow(10.0, db / 20.0)); // the gain at the middle of the slope
			const double rcp_q = type == Peak
				? 2.0 * std::sinh(std::log(2.0) / 2.0 * octaves * w / sn)
				: std::sqrt((g + 1.0 / g) * (1.0 / 0.75 - 1.0) + 2.0);
			const double alpha = sn / 2.0 * rcp_q, q = 2.0 * std::sqrt(g) * alpha;
			double a[3], b[3];
			if (type == Peak)
			{
				b[0] = 1.0 + alpha * g, b[1] = -2.0 * cs, b[2] = 1.0 - alpha * g;
				a[0] = 1.0 + alpha / g, a[1] = -2.0 * cs, a[2] = 1.0 - alpha / g;
			}
			else
			{
				const double k = type == LowShelf ? 1.0 : -1.0; // the high shelf mirrors the low one
				b[0] = g * ((g + 1.0) - k * (g - 1.0) * cs + q);
				b[1] = k * 2.0 * g * ((g - 1.0) - k * (g + 1.0) * cs);
				b[2] = g * ((g + 1.0) - k * (g - 1.0) * cs - q);
				a[0] = (g + 1.0) + k * (g - 1.0) * cs + q;
				a[1] = -k * 2.0 * ((g - 1.0) + k * (g + 1.0) * cs);
				a[2] = (g + 1.0) + k * (g - 1.0) * cs - q;
			}
			return { float(b[0] / a[0]), float(b[1] / a[0]), float(b[2] / a[0]), float(a[1] / a[0]), float(a[2] / a[0]) };
		}

		Table()
		{
			// low shelf Hz, dB | peak Hz, octaves, dB | peak Hz, octaves, dB | high shelf Hz, dB
			static const double eq[6][10] = {
				{ 338, 7.81, 1096, 0.181, -5.78, 2940, 0.180, -9.40, 5099, -3.79 },
				{ 132, -16.24, 200, 1.000, 14.64, 6934, 0.966, 7.75, 5063, -3.72 },
				{ 132, -16.24, 811, 0.388, 18.00, 4739, 0.452, 3.65, 5081, -3.76 },
				{ 800, 18.00, 657, 0.233, -13.63, 2317, 0.112, -6.15, 9855, 8.21 },
				{ 132, -16.24, 341, 0.924, -11.16, 8000, 1.000, -3.76, 5063, -3.72 },
				{ 338, 7.81, 2897, 0.720, 14.13, 1859, 0.321, 12.87, 4861, 4.82 },
			};
			for (int i = 0; i < 6; ++i)
			{
				const double* e = eq[i];
				s[i * 4 + 0] = Make(LowShelf, e[0], 0.0, e[1]);
				s[i * 4 + 1] = Make(Peak, e[2], e[3], e[4]);
				s[i * 4 + 2] = Make(Peak, e[5], e[6], e[7]);
				s[i * 4 + 3] = Make(HighShelf, e[8], 0.0, e[9]);
			}
			// IMSC plays the chain at -9.6 dB, which is 5-12 dB louder than no mask at all (footsteps clip). At -20 dB
			// footsteps stay as loud as they were and wide-band noise drops by 5 dB.
			gain = float(std::pow(10.0, -20.0 / 20.0));
		}
	};
	static const Table& Curve()
	{
		static const Table table;
		return table;
	}

	static float Wanted()
	{
		const float v = psSoundHelmet;
		return v > 0.f ? (v < 1.f ? v : 1.f) : 0.f; // NaN is off
	}

	float z1[kSections][4], z2[kSections][4]; // left and right side by side; the heap may not align a __m128
	float mix = 0.f;

	void Clear()
	{
		for (int i = 0; i < kSections; ++i)
			for (int c = 0; c < 4; ++c)
				z1[i][c] = z2[i][c] = 0.f;
	}

	template <typename Load, typename Store>
	void Run(int frames, Load load, Store store)
	{
		const float wanted = Wanted();
		if (mix <= 0.f && wanted <= 0.f)
			return;
		const Table& curve = Curve();
		const float step = 1.f / (kFadeSeconds * kRate), level = curve.gain * psSoundHelmetVolume;
		// Keeps the filters' memory out of the denormal range in silence, far below anything audible.
		const __m128 bias = _mm_set1_ps(1e-15f);
		__m128 wet[kChunk];
		for (int done = 0; done < frames;)
		{
			const int count = frames - done < kChunk ? frames - done : kChunk;
			for (int i = 0; i < count; ++i)
				wet[i] = _mm_add_ps(load(done + i), bias);
			for (int s = 0; s < kSections; ++s)
			{
				const Section& c = curve.s[s];
				const __m128 b0 = _mm_set1_ps(c.b0), b1 = _mm_set1_ps(c.b1), b2 = _mm_set1_ps(c.b2);
				const __m128 a1 = _mm_set1_ps(c.a1), a2 = _mm_set1_ps(c.a2);
				__m128 m1 = _mm_loadu_ps(z1[s]), m2 = _mm_loadu_ps(z2[s]);
				for (int i = 0; i < count; ++i)
				{
					const __m128 x = wet[i];
					const __m128 y = _mm_add_ps(_mm_mul_ps(x, b0), m1);
					m1 = _mm_add_ps(_mm_sub_ps(_mm_mul_ps(x, b1), _mm_mul_ps(y, a1)), m2);
					m2 = _mm_sub_ps(_mm_mul_ps(x, b2), _mm_mul_ps(y, a2));
					wet[i] = y;
				}
				_mm_storeu_ps(z1[s], m1), _mm_storeu_ps(z2[s], m2);
			}
			for (int i = 0; i < count; ++i)
			{
				if (mix < wanted)
					mix = mix + step < wanted ? mix + step : wanted;
				else if (mix > wanted)
					mix = mix - step > wanted ? mix - step : wanted;
				store(done + i, _mm_add_ps(_mm_mul_ps(load(done + i), _mm_set1_ps(1.f - mix)),
					_mm_mul_ps(wet[i], _mm_set1_ps(mix * level))));
			}
			done += count;
		}
		if (mix <= 0.f)
			Clear();
	}

public:
	CSoundHelmetFilter() { Clear(); }

	// A new sound starts as the others already are, without a fade.
	void Start()
	{
		Clear();
		mix = Wanted();
	}

	// Interleaved stereo float, in place.
	void ProcessStereo(float* pcm, int frames)
	{
		Run(frames,
			[pcm](int i) { return _mm_setr_ps(pcm[i * 2], pcm[i * 2 + 1], 0.f, 0.f); },
			[pcm](int i, __m128 v) { _mm_storel_pi(reinterpret_cast<__m64*>(pcm + i * 2), v); });
	}

	// Interleaved 16-bit samples, one or two channels, in place.
	void Process16(short* pcm, int frames, int channels)
	{
		const auto round = [](__m128 v)
		{
			return _mm_packs_epi32(_mm_cvtps_epi32(_mm_max_ps(_mm_set1_ps(-32768.f), _mm_min_ps(_mm_set1_ps(32767.f), v))), _mm_setzero_si128());
		};
		if (channels == 1)
			Run(frames,
				[pcm](int i) { return _mm_set_ss(float(pcm[i])); },
				[pcm, round](int i, __m128 v) { pcm[i] = short(_mm_extract_epi16(round(v), 0)); });
		else
			Run(frames,
				[pcm](int i) { return _mm_setr_ps(float(pcm[i * 2]), float(pcm[i * 2 + 1]), 0.f, 0.f); },
				[pcm, round](int i, __m128 v)
				{
					const __m128i s = round(v);
					pcm[i * 2] = short(_mm_extract_epi16(s, 0)), pcm[i * 2 + 1] = short(_mm_extract_epi16(s, 1));
				});
	}
};
