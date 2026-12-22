// Pure-C++ car audio synthesis driven by drift::EngineModel.
//
// Engine tone comes from the model's per-cylinder exhaust pulses (collector
// pressure) and its main harmonic orders (load/boost/rpm/cut change them);
// exhaust resonances, load-dependent brightness, intake roar, turbo whistle,
// blow-off, overrun crackle, limiter cut, gear whine, plus per-wheel tyre
// scrub/squeal and road/wind noise. No samples. Runs on the audio thread; the
// Unreal wrapper (DriftAudio.h) converts FDriftAudioParams to AudioParams.
#pragma once

#include <cstdint>

#include "drift/EngineModel.h"

namespace drift {

/** One tyre, as the sound needs it. */
struct AudioWheel
{
	float SlipRatio = 0.f;
	float SlipAngle = 0.f;     // rad
	float Load = 0.f;          // N; 0 = in the air
	bool bOnRoad = true;       // false: gravel/grass/dirt/sand -> rumble instead of squeal
	float Pan = 0.f;           // -1 left .. +1 right
};

/** What the synth needs from the car, sent once a game frame. */
struct AudioParams
{
	float Rpm = 0.f;
	float Throttle = 0.f;      // 0..1
	float Load = 0.f;          // -1 (engine braking) .. 1 (full torque)
	int Gear = 0;              // -1 R, 0 N, 1..
	bool bLimiter = false;     // rev limiter cutting fuel
	float BoostBar = 0.f;      // turbo boost, bar (gauge)
	float SpeedMs = 0.f;
	int Cylinders = 4;
	bool bTurbo = false;
	int FiringOrder[kMaxCylinders] = {1, 3, 4, 2, 0, 0, 0, 0, 0, 0, 0, 0};   // 1-based; invalid = default for the count
	float DisplacementL = 2.f;
	float IdleRpm = 900.f;
	float LimiterRpm = 7500.f;
	AudioWheel Wheels[4];
};

/** [DriftAudio] in DefaultGame.ini. Gains are linear (1 = default level, 0 = off). */
struct AudioConfig
{
	bool bEnabled = true;
	float MasterGain = 0.8f;
	float EngineGain = 1.f;
	float IntakeGain = 0.6f;
	float ExhaustNoiseGain = 0.4f;
	float TurboGain = 0.3f;
	float BlowOffGain = 0.5f;
	float CrackleGain = 0.4f;
	float GearWhineGain = 0.f;
	float TyreGain = 0.8f;
	float SquealGain = 1.f;
	float ScrubGain = 0.6f;
	float OffRoadGain = 0.7f;
	float RoadGain = 0.25f;
	int Cylinders = 4;               // fallback when AudioParams::Cylinders is unset
	float LimiterHz = 16.f;          // fuel-cut bounce rate on the limiter
	float ExhaustResonanceHz = 140.f;  // muffler/tailpipe body
	float ExhaustResonance2Hz = 480.f; // pipe "honk"
	float TurboMinHz = 1800.f;         // whistle pitch just spooling
	float TurboMaxHz = 7500.f;         // ... at TurboRefBar
	float TurboRefBar = 1.f;
	float BlowOffMinBar = 0.3f;        // boost needed for a blow-off on throttle lift
	float TyreSlipThreshold = 0.08f;   // combined slip where squeal starts
	float TyreSlipFull = 0.35f;        // ... and is at full level
	float TyreRefLoad = 3500.f;        // N; a tyre at this load squeals at full level
	float SquealHz = 950.f;
	float TyreStereoWidth = 0.7f;      // 0 = mono tyres, 1 = hard left/right
};

/** Cytomic (Simper) trapezoidal state-variable filter: stable under per-block retuning. */
struct Svf
{
	float IC1 = 0.f, IC2 = 0.f;
	float A1 = 1.f, A2 = 0.f, A3 = 0.f, K = 1.f;

	void Set(float Hz, float Q, float InvRate);
	void CopyTuning(const Svf& O) { A1 = O.A1; A2 = O.A2; A3 = O.A3; K = O.K; }
	inline void Tick(float In, float& Lp, float& Bp)
	{
		const float V3 = In + 1e-20f - IC2;   // tiny offset: states never go denormal
		const float V1 = A1 * IC1 + A2 * V3;
		const float V2 = IC2 + A2 * IC1 + A3 * V3;
		IC1 = 2.f * V1 - IC1;
		IC2 = 2.f * V2 - IC2;
		Lp = V2;
		Bp = V1;
	}
	inline float Low(float In) { float L, B; Tick(In, L, B); return L; }
	/** Band-pass with unity gain at the centre frequency. */
	inline float Band(float In) { float L, B; Tick(In, L, B); return B * K; }
	inline float High(float In) { float L, B; Tick(In, L, B); return In - K * B - L; }
};

/** xorshift32 white noise, -1..1. */
struct Noise
{
	uint32_t S = 0x9E3779B9u;
	inline float Next()
	{
		S ^= S << 13;
		S ^= S >> 17;
		S ^= S << 5;
		return static_cast<float>(static_cast<int32_t>(S)) * (1.f / 2147483648.f);
	}
	inline float Next01() { return 0.5f * (Next() + 1.f); }
};

/** One-pole smoother, run per sample so parameter steps never zipper. */
struct Smooth
{
	float V = 0.f, A = 1.f;
	void Init(float Seconds, float Rate);
	inline float Tick(float Target) { V += A * (Target - V) + 1e-25f; return V; }
};

/** The DSP itself: plain C++, owned by UDriftEngineSynth, used only on the audio render thread. */
class AudioRenderer
{
public:
	void Init(int InSampleRate);
	/** Interleaved output, Frames x Channels. */
	void Render(const AudioParams& P, const AudioConfig& C, float* Out, int Frames, int Channels);

	/** Last model state (diagnostics/tests). */
	const EngineModel& Model() const { return Engine; }

private:
	static constexpr int kBlock = 32;      // control rate: filter retuning every 32 samples
	static constexpr int kMaxHarm = kMaxEngineOrders;

	struct WheelVoice
	{
		Svf SquealBp, ScrubBp, RumbleLp, CrunchBp;
		Smooth Squeal, Scrub, Rumble, Pitch, Vibrato, Grain;
		Noise NoiseGen, NoiseGen2;
		float Phase = 0.f;
		float Detune = 1.f;
		float GainL = 1.f, GainR = 1.f;
		float SquealT = 0.f, ScrubT = 0.f, RumbleT = 0.f, PitchT = 1.f, VibT = 0.f, GrainT = 0.f;
		float ToneMix = 1.f;
		bool bActive = false;
	};

	void BlockControl(const AudioParams& P, const AudioConfig& C, int Cyl);
	float EngineSample(const AudioParams& P, const AudioConfig& C, int Cyl);
	void TyreSample(const AudioConfig& C, float& L, float& R);

	float Rate = 48000.f, InvRate = 1.f / 48000.f;
	uint32_t BlockCount = 0;

	// Engine model + inputs
	EngineModel Engine;
	EngineInputs ModelCtrl;       // per-block control values
	EngineInputs ModelAudio;      // per-sample smoothed values

	// Engine state
	Smooth RpmS, ThrS, LoadS, BoostS, ThrFastS, ThrSlowS, LimEnvS, BovAtkS, TurboLvlS, WhineS, RoadS;
	Svf ExDc, ExRes1, ExRes2, ExLp1, ExLp2, IntakeBp, RaspBp, PopBp, TurboBp, BovBp, RoadLp;
	Noise NoiseGen, NoiseGen2, PopNoiseGen;
	int NumHarm = 8;
	int LastSlot = -1;
	float LimPhase = 0.f;
	bool bLimiterWas = false, bCutting = false;
	float PopEnv = 0.f, PopDecay = 0.f;
	float OverrunTime = 0.f;
	float BovEnv = 0.f, BovDecay = 0.f;
	bool bBovArmed = true;
	float TurboPhase = 0.f, TurboHz = 2000.f, TurboLvlT = 0.f;
	float WhinePhase = 0.f, WhineT = 0.f;
	float RoadT = 0.f;

	WheelVoice Wheels[4];
};

}  // namespace drift
