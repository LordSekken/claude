#include "drift/AudioSynth.h"

#include <algorithm>
#include <cmath>

namespace drift {

namespace {
	constexpr float ASPi = 3.14159265358979323846f;
	constexpr float ASTwoPi = 6.28318530717958647692f;
	constexpr float ASRpmRef = 8000.f;      // rpm that counts as "high" for levels/brightness
	constexpr float ASLimiterDuty = 0.45f;  // fraction of each limiter period with the fuel cut
	constexpr float ASWheelDetune[4] = {1.f, 1.035f, 0.96f, 0.99f};   // tyres never squeal in unison

	inline float ASClamp(float X, float Lo, float Hi) { return X < Lo ? Lo : (X > Hi ? Hi : X); }
	inline float ASMin(float A, float B) { return A < B ? A : B; }
	inline float ASMax(float A, float B) { return A > B ? A : B; }
	inline float ASAbs(float A) { return A < 0.f ? -A : A; }
	inline float ASLerp(float A, float B, float T) { return A + (B - A) * T; }
	inline float ASSqrt(float A) { return std::sqrt(A); }
	inline float ASPow(float A, float B) { return std::pow(A, B); }
	inline float ASTan(float A) { return std::tan(A); }
	inline float ASExp(float A) { return std::exp(A); }
	inline float ASSin(float A) { return std::sin(A); }
	inline float ASCos(float A) { return std::cos(A); }
	inline void ASSinCos(float* S, float* C, float A) { *S = std::sin(A); *C = std::cos(A); }
	inline float ASSmoothStep(float E0, float E1, float X)
	{
		const float T = ASClamp((X - E0) / (E1 - E0), 0.f, 1.f);
		return T * T * (3.f - 2.f * T);
	}
	inline float ASSoftClip(float X)
	{
		X = ASClamp(X, -3.f, 3.f);
		return X * (27.f + X * X) / (27.f + 9.f * X * X);
	}
	inline float ASWrap01(float X) { return X >= 1.f ? X - 1.f : X; }

	bool ASValidFiring(const int* Order, int Cyl) {
		if (Cyl < 1 || Cyl > kMaxCylinders) return false;
		bool Seen[kMaxCylinders] = {};
		for (int I = 0; I < Cyl; ++I) {
			const int C = Order[I];
			if (C < 1 || C > Cyl || Seen[C - 1]) return false;
			Seen[C - 1] = true;
		}
		return true;
	}

	EngineSpec ASSpecFromParams(const AudioParams& P, int Cyl) {
		EngineSpec S;
		S.cylinders = Cyl;
		S.turbo = P.bTurbo;
		S.displacement_l = static_cast<double>(ASClamp(P.DisplacementL, 0.3f, 10.f));
		S.idle_rpm = P.IdleRpm > 100.f ? static_cast<double>(P.IdleRpm) : 900.0;
		S.limiter_rpm = P.LimiterRpm > 500.f ? static_cast<double>(P.LimiterRpm) : 7500.0;
		if (ASValidFiring(P.FiringOrder, Cyl)) {
			for (int I = 0; I < kMaxCylinders; ++I) S.firing_order[I] = I < Cyl ? P.FiringOrder[I] : 0;
		} else if (Cyl == 4) {
			S.firing_order[0] = 1; S.firing_order[1] = 3; S.firing_order[2] = 4; S.firing_order[3] = 2;
		} else {
			for (int I = 0; I < kMaxCylinders; ++I) S.firing_order[I] = I < Cyl ? I + 1 : 0;
		}
		return S;
	}

	bool ASSameSpec(const EngineSpec& A, const EngineSpec& B) {
		if (A.cylinders != B.cylinders || A.turbo != B.turbo || std::fabs(A.displacement_l - B.displacement_l) > 1e-4 ||
		    std::fabs(A.idle_rpm - B.idle_rpm) > 0.5 || std::fabs(A.limiter_rpm - B.limiter_rpm) > 0.5) return false;
		for (int I = 0; I < kMaxCylinders; ++I) {
			if (A.firing_order[I] != B.firing_order[I]) return false;
		}
		return true;
	}
}  // namespace

// --- Small DSP pieces -------------------------------------------------------------

void Svf::Set(float Hz, float Q, float InvRate)
{
	const float G = std::tan(ASPi * ASClamp(Hz * InvRate, 1e-5f, 0.45f));
	K = 1.f / ASMax(Q, 0.05f);
	A1 = 1.f / (1.f + G * (G + K));
	A2 = G * A1;
	A3 = G * A2;
}

void Smooth::Init(float Seconds, float Rate)
{
	A = 1.f - ASExp(-1.f / (Seconds * Rate));
}

// --- Renderer (audio render thread) ----------------------------------------------

void AudioRenderer::Init(int InSampleRate)
{
	Rate = static_cast<float>(ASMax(static_cast<float>(InSampleRate), 8000.f));
	InvRate = 1.f / Rate;

	RpmS.Init(0.025f, Rate);
	ThrS.Init(0.03f, Rate);
	LoadS.Init(0.05f, Rate);
	BoostS.Init(0.05f, Rate);
	ThrFastS.Init(0.012f, Rate);
	ThrSlowS.Init(0.15f, Rate);
	LimEnvS.Init(0.003f, Rate);
	BovAtkS.Init(0.004f, Rate);
	TurboLvlS.Init(0.03f, Rate);
	WhineS.Init(0.05f, Rate);
	RoadS.Init(0.1f, Rate);
	PopDecay = ASExp(-1.f / (0.012f * Rate));
	BovDecay = ASExp(-1.f / (0.22f * Rate));

	NoiseGen.S = 0x12345678u;
	NoiseGen2.S = 0x2468ACE1u;
	PopNoiseGen.S = 0x0BADF00Du;

	Engine.Configure(EngineSpec{});
	ModelCtrl = EngineInputs{};
	ModelAudio = EngineInputs{};
	NumHarm = 8;
	LastSlot = -1;
	LimPhase = 0.f;
	bLimiterWas = bCutting = false;
	PopEnv = 0.f;
	OverrunTime = 0.f;
	BovEnv = 0.f;
	bBovArmed = true;
	TurboPhase = 0.f;
	TurboHz = 2000.f;
	TurboLvlT = 0.f;
	WhinePhase = 0.f;
	WhineT = 0.f;
	RoadT = 0.f;
	BlockCount = 0;

	for (int W = 0; W < 4; ++W)
	{
		WheelVoice& V = Wheels[W];
		V.Squeal.Init(0.035f, Rate);
		V.Scrub.Init(0.035f, Rate);
		V.Rumble.Init(0.05f, Rate);
		V.Pitch.Init(0.06f, Rate);
		V.Pitch.V = 1.f;
		V.Vibrato.Init(0.03f, Rate);
		V.Grain.Init(0.002f, Rate);
		V.NoiseGen.S = 0xA5A5A5A5u + 0x9E3779B9u * static_cast<uint32_t>(W + 1);
		V.NoiseGen2.S = 0x5A5A5A5Au + 0x7F4A7C15u * static_cast<uint32_t>(W + 1);
		V.Detune = ASWheelDetune[W];
		V.bActive = false;
	}
}

void AudioRenderer::Render(const AudioParams& P, const AudioConfig& C, float* Out, int Frames, int Channels)
{
	const int Cyl = static_cast<int>(ASClamp(static_cast<float>(P.Cylinders > 0 ? P.Cylinders : C.Cylinders), 1.f, 12.f));
	int Done = 0;
	while (Done < Frames)
	{
		const int N = Frames - Done < kBlock ? Frames - Done : kBlock;
		BlockControl(P, C, Cyl);
		for (int I = 0; I < N; ++I)
		{
			const float E = EngineSample(P, C, Cyl);
			float L = E, R = E;
			TyreSample(C, L, R);
			L = ASSoftClip(L * C.MasterGain);
			R = ASSoftClip(R * C.MasterGain);
			float* F = Out + static_cast<int64_t>(Done + I) * Channels;
			if (Channels == 1)
			{
				F[0] = 0.5f * (L + R);
			}
			else
			{
				F[0] = L;
				F[1] = R;
				for (int Ch = 2; Ch < Channels; ++Ch)
				{
					F[Ch] = 0.f;
				}
			}
		}
		Done += N;
	}
}

void AudioRenderer::BlockControl(const AudioParams& P, const AudioConfig& C, int Cyl)
{
	++BlockCount;
	const float BlockSec = kBlock * InvRate;
	const float Rpm = RpmS.V, Thr = ThrS.V;
	const float RpmN = ASClamp(Rpm / ASRpmRef, 0.f, 1.2f);

	// Reconfigure the engine model when the car's engine spec changes
	// (cylinders, firing order, displacement, idle/limiter, turbo).
	const EngineSpec NewSpec = ASSpecFromParams(P, Cyl);
	const int NewHarm = 2 * Cyl < kMaxHarm ? 2 * Cyl : kMaxHarm;
	if (!ASSameSpec(Engine.Spec(), NewSpec) || NumHarm != NewHarm)
	{
		Engine.Configure(NewSpec);
		NumHarm = NewHarm;
		LastSlot = -1;
	}

	ModelCtrl.rpm = Rpm;
	ModelCtrl.throttle = Thr;
	ModelCtrl.load = LoadS.V;
	ModelCtrl.boost_bar = BoostS.V;
	ModelCtrl.cut = bCutting;
	// Harmonic orders change with rpm/load/boost; refresh at ~94 Hz (every 16 blocks at 48 kHz).
	if ((BlockCount & 15u) == 1u || BlockCount <= 2u)
	{
		Engine.UpdateHarmonics(ModelCtrl, NumHarm);
	}

	// Exhaust: fixed pipe resonances, low-pass opening up with rpm and throttle
	// (more gas flow and sharper blowdown = brighter).
	ExDc.Set(15.f, 0.707f, InvRate);
	ExRes1.Set(C.ExhaustResonanceHz, 1.8f, InvRate);
	ExRes2.Set(C.ExhaustResonance2Hz, 2.5f, InvRate);
	ExLp1.Set(450.f + 4200.f * RpmN * (0.35f + 0.65f * Thr), 0.6f, InvRate);
	ExLp2.CopyTuning(ExLp1);
	IntakeBp.Set(200.f + 0.2f * Rpm, 1.1f, InvRate);          // induction roar follows rpm
	RaspBp.Set(900.f + 1500.f * RpmN, 0.8f, InvRate);
	PopBp.Set(1100.f, 0.7f, InvRate);
	BovBp.Set(1300.f + 2400.f * BovEnv, 1.3f, InvRate);        // "pssh" falls in pitch as it empties

	// Turbo: compressor speed ~ sqrt(pressure rise) (centrifugal compressor).
	const float Shaft = ASClamp(ASSqrt(ASMax(BoostS.V, 0.f) / C.TurboRefBar), 0.f, 1.2f);
	TurboHz = C.TurboMinHz + (C.TurboMaxHz - C.TurboMinHz) * Shaft;
	TurboBp.Set(TurboHz, 16.f, InvRate);
	TurboLvlT = C.TurboGain * Shaft * Shaft * (0.35f + 0.65f * Thr);

	WhineT = (C.GearWhineGain > 0.f && P.Gear != 0) ? C.GearWhineGain * (0.2f + ASAbs(LoadS.V)) * RpmN : 0.f;

	// Overrun crackle is strongest just after lifting, then dies out.
	const bool bOverrun = LoadS.V < -0.02f && Thr < 0.05f && Rpm > 2500.f;
	OverrunTime = bOverrun ? OverrunTime + BlockSec : 0.f;

	// Rolling road + wind, ~speed^1.5.
	const float Speed = ASMax(P.SpeedMs, 0.f);
	RoadT = C.RoadGain * ASPow(ASMin(Speed / 40.f, 1.5f), 1.5f);
	RoadLp.Set(120.f + 8.f * Speed, 0.7f, InvRate);

	// Tyres: combined slip sqrt(sr^2 + tan(sa)^2) above a threshold, weighted by load.
	const float SlipThr = C.TyreSlipThreshold, SlipFull = ASMax(C.TyreSlipFull, SlipThr + 0.01f);
	for (int Wi = 0; Wi < 4; ++Wi)
	{
		const AudioWheel& W = P.Wheels[Wi];
		WheelVoice& V = Wheels[Wi];
		const float TanA = ASTan(ASClamp(W.SlipAngle, -1.4f, 1.4f));
		const float Comb = ASMin(ASSqrt(W.SlipRatio * W.SlipRatio + TanA * TanA), 3.f);
		const float LoadF = W.Load < 150.f ? 0.f : ASPow(ASMin(W.Load / C.TyreRefLoad, 1.8f), 0.7f);
		// Sliding needs speed - car speed, or wheel spin (burnout from rest).
		const float Slide = ASClamp(ASMax(Speed, 8.f * ASMin(ASAbs(W.SlipRatio), 1.f)) / 4.f, 0.f, 1.f);
		if (W.bOnRoad)
		{
			V.SquealT = ASSmoothStep(SlipThr, SlipFull, Comb) * LoadF * Slide;
			V.ScrubT = ASSmoothStep(0.5f * SlipThr, SlipFull, Comb) * LoadF * Slide;   // scrub starts before squeal
			V.RumbleT = 0.f;
		}
		else
		{
			V.SquealT = V.ScrubT = 0.f;
			V.RumbleT = LoadF * ASClamp(Speed / 15.f, 0.f, 1.2f) * (0.5f + 0.5f * ASSmoothStep(0.5f * SlipThr, SlipFull, Comb));
		}
		V.PitchT = 1.f + 0.3f * ASClamp((Comb - SlipThr) / (1.f - ASMin(SlipThr, 0.9f)), 0.f, 1.f);
		V.ToneMix = 1.f - 0.5f * ASSmoothStep(0.6f, 1.5f, Comb);    // huge slip: more hiss than tone
		const float Pan = ASClamp(W.Pan * C.TyreStereoWidth, -1.f, 1.f);
		const float Ang = (Pan + 1.f) * (0.25f * ASPi);
		V.GainL = 1.41421356f * ASCos(Ang);   // equal power, 1/1 at the centre
		V.GainR = 1.41421356f * ASSin(Ang);
		if ((BlockCount & 31u) == 0u)
		{
			V.VibT = V.NoiseGen2.Next();                // ~20 ms random wobble of the squeal
		}
		const float G = V.NoiseGen2.Next01();
		V.GrainT = G * G * G;                        // sparse gravel hits
		V.bActive = V.SquealT + V.ScrubT + V.RumbleT > 1e-4f || V.Squeal.V + V.Scrub.V + V.Rumble.V > 1e-4f;
		if (V.bActive)
		{
			V.SquealBp.Set(C.SquealHz * V.Detune * V.Pitch.V, 7.f, InvRate);
			V.ScrubBp.Set(ASMin(300.f + 12.f * Speed, 900.f), 0.9f, InvRate);
			V.RumbleLp.Set(ASMin(80.f + 5.f * Speed, 400.f), 0.7f, InvRate);
			V.CrunchBp.Set(2400.f, 1.f, InvRate);
		}
	}
}

float AudioRenderer::EngineSample(const AudioParams& P, const AudioConfig& C, int Cyl)
{
	const float Rpm = RpmS.Tick(ASMax(P.Rpm, 0.f));
	const float Thr = ThrS.Tick(ASClamp(P.Throttle, 0.f, 1.f));
	LoadS.Tick(ASClamp(P.Load, -1.f, 1.f));
	const float Boost = BoostS.Tick(ASMax(P.BoostBar, 0.f));
	const float ThrFast = ThrFastS.Tick(P.Throttle);
	const float ThrSlow = ThrSlowS.Tick(P.Throttle);

	// Limiter: fuel cut for ASLimiterDuty of each period, starting the moment it hits.
	if (P.bLimiter)
	{
		LimPhase = bLimiterWas ? ASWrap01(LimPhase + C.LimiterHz * InvRate) : 0.f;
	}
	bLimiterWas = P.bLimiter;
	bCutting = P.bLimiter && LimPhase < ASLimiterDuty;
	const float Cut = LimEnvS.Tick(bCutting ? 1.f : 0.f);

	// Blow-off: a fast throttle lift (fast follower drops well below the slow one) with boost up.
	if (bBovArmed && ThrSlow - ThrFast > 0.3f && Boost > C.BlowOffMinBar)
	{
		BovEnv = ASClamp(Boost / C.TurboRefBar, 0.3f, 1.f);
		bBovArmed = false;
	}
	else if (!bBovArmed && ThrFast > 0.6f)
	{
		bBovArmed = true;
	}
	BovEnv = BovEnv > 1e-5f ? BovEnv * BovDecay : 0.f;
	const float Bov = BovAtkS.Tick(BovEnv);

	// Engine off/stalled: fade below ~450 rpm instead of clicking.
	const float On = ASSmoothStep(150.f, 450.f, Rpm);
	if (On <= 0.f)
	{
		return 0.f;
	}

	// Engine model: advance the crank one audio sample and take its pulses/harmonics.
	ModelAudio.rpm = Rpm;
	ModelAudio.throttle = Thr;
	ModelAudio.load = LoadS.V;
	ModelAudio.boost_bar = Boost;
	ModelAudio.cut = bCutting;
	Engine.Advance(InvRate, ModelAudio);
	const EngineOutput& O = Engine.Output();
	const float Phase = static_cast<float>(O.cycle_phase);

	// Firing slot change: overrun / limiter crackle lives on firing events.
	const int Slot = static_cast<int>(ASClamp(static_cast<float>(O.firing_slot), 0.f, static_cast<float>(Cyl - 1)));
	if (Slot != LastSlot)
	{
		LastSlot = Slot;
		if (C.CrackleGain > 0.f)
		{
			float Chance = 0.f;
			if (bCutting)
			{
				Chance = 0.25f;   // unburnt fuel lighting in the hot exhaust
			}
			else if (OverrunTime > 0.f)
			{
				Chance = 0.06f * ASSmoothStep(2500.f, 6500.f, Rpm) * ASExp(-OverrunTime / 1.5f);
			}
			if (Chance > 0.f && PopNoiseGen.Next01() < Chance)
			{
				PopEnv = ASMax(PopEnv, 0.4f + 0.6f * PopNoiseGen.Next01());
			}
		}
	}

	// Exhaust pressure pulses from the model's collector (per-cylinder blowdown
	// summed after the runner delay, in firing order).
	const float RawPulse = static_cast<float>(O.collector_pulse);
	const float Shape = ASClamp(static_cast<float>(O.intake_pulse), 0.f, 1.f);

	// Additive harmonic layer straight from the model's main orders: the same
	// collector waveform decomposed into k = 1..NumHarm cycle orders (k = Cyl is
	// the firing frequency). Cosine + sine recurrences share one sincos.
	float S1, C1;
	ASSinCos(&S1, &C1, ASTwoPi * Phase);
	float Cprev = 1.f, Ccur = C1, Sprev = 0.f, Scur = S1;
	float Add = 0.f;
	for (int K = 1; K <= NumHarm; ++K)
	{
		Add += static_cast<float>(O.harmonics_cos[K]) * Ccur + static_cast<float>(O.harmonics_sin[K]) * Scur;
		const float NextC = 2.f * C1 * Ccur - Cprev;
		const float NextS = 2.f * C1 * Scur - Sprev;
		Cprev = Ccur; Ccur = NextC;
		Sprev = Scur; Scur = NextS;
	}
	Add *= 0.5f;

	// Crackle: a short noise burst; part of it goes through the pipe as a thump.
	const float PopN = PopNoiseGen.Next();
	PopEnv = PopEnv > 1e-5f ? PopEnv * PopDecay : 0.f;
	const float Pop = PopEnv * PopN * C.CrackleGain;

	// Exhaust: DC block -> pipe resonances -> 24 dB low-pass.
	float Ex = ExDc.High(RawPulse + Add + 0.8f * Pop);
	Ex = 0.5f * Ex + 1.1f * ExRes1.Band(Ex) + 0.6f * ExRes2.Band(Ex);
	Ex = ExLp2.Low(ExLp1.Low(Ex));

	const float N1 = NoiseGen.Next(), N2 = NoiseGen2.Next();
	const float RpmN = ASClamp(Rpm / ASRpmRef, 0.f, 1.2f);
	// Rasp: turbulent noise riding on each exhaust pulse.
	const float Rasp = 4.f * RaspBp.Band(N1 * RawPulse);
	// Intake roar: rises with throttle opening, pulsing with the induction strokes.
	const float Intake = 3.f * IntakeBp.Band(N2) * (0.65f + 0.35f * Shape);

	const float IdleBoost = 1.f + 1.4f * (1.f - ASSmoothStep(1000.f, 3200.f, Rpm));   // keep idle rumble audible
	const float ExLevel = (0.45f + 0.55f * RpmN) * (0.6f + 0.4f * Thr) * IdleBoost;
	const float RaspLevel = C.ExhaustNoiseGain * (0.25f + 0.75f * Thr) * (0.3f + 0.7f * RpmN);
	const float IntakeLevel = C.IntakeGain * Thr * ASSqrt(Thr) * (0.2f + 0.8f * RpmN) * (1.f - 0.8f * Cut);
	float Out = C.EngineGain * (0.45f * Ex * ExLevel + Rasp * RaspLevel + Intake * IntakeLevel);
	Out += 4.f * PopBp.Band(Pop);

	// Turbo whistle: a tone plus narrow noise at the compressor pitch.
	const float TurboLvl = TurboLvlS.Tick(TurboLvlT);
	if (TurboLvl > 1e-5f)
	{
		TurboPhase = ASWrap01(TurboPhase + TurboHz * InvRate);
		Out += TurboLvl * (0.5f * ASSin(ASTwoPi * TurboPhase) + 5.f * TurboBp.Band(N1));
	}
	if (Bov > 1e-5f)
	{
		Out += 3.f * C.BlowOffGain * Bov * BovBp.Band(N2);
	}
	// Straight-cut gear whine (input-shaft mesh, ~23 teeth).
	const float Whine = WhineS.Tick(WhineT);
	if (Whine > 1e-5f)
	{
		WhinePhase = ASWrap01(WhinePhase + Rpm * (23.f / 60.f) * InvRate);
		Out += 0.3f * Whine * ASSin(ASTwoPi * WhinePhase);
	}
	return On * Out;
}

void AudioRenderer::TyreSample(const AudioConfig& C, float& L, float& R)
{
	const float Road = RoadS.Tick(RoadT);
	if (Road > 1e-5f)
	{
		const float RoadOut = 3.f * Road * RoadLp.Low(NoiseGen2.Next());
		L += RoadOut;
		R += RoadOut;
	}
	const float TyreScale = 0.5f * C.TyreGain;
	for (WheelVoice& V : Wheels)
	{
		if (!V.bActive)
		{
			continue;
		}
		const float Sq = V.Squeal.Tick(V.SquealT);
		const float Sc = V.Scrub.Tick(V.ScrubT);
		const float Rb = V.Rumble.Tick(V.RumbleT);
		const float Pt = V.Pitch.Tick(V.PitchT);
		const float Vib = V.Vibrato.Tick(V.VibT);
		const float Gr = V.Grain.Tick(V.GrainT);
		const float N = V.NoiseGen.Next();
		float Out = 4.f * C.ScrubGain * Sc * V.ScrubBp.Band(N);
		if (Sq > 1e-5f)
		{
			// Squeal: stick-slip tone (fundamental + 2nd harmonic) with a little
			// wobble, plus narrow-band noise at the same pitch.
			V.Phase = ASWrap01(V.Phase + C.SquealHz * V.Detune * Pt * (1.f + 0.02f * Vib) * InvRate);
			float S, Co;
			ASSinCos(&S, &Co, ASTwoPi * V.Phase);
			const float Tone = S + 0.35f * 2.f * S * Co;
			Out += C.SquealGain * Sq * (1.f + 0.25f * Vib) * (0.5f * V.ToneMix * Tone + 6.f * V.SquealBp.Band(N));
		}
		if (Rb > 1e-5f)
		{
			Out += C.OffRoadGain * Rb * (6.f * V.RumbleLp.Low(N) + 3.f * Gr * V.CrunchBp.Band(V.NoiseGen2.Next()));
		}
		Out *= TyreScale;
		L += Out * V.GainL;
		R += Out * V.GainR;
	}
}

}  // namespace drift
