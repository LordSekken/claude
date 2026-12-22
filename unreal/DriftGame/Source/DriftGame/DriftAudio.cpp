#include "DriftAudio.h"

#include "Misc/ConfigCacheIni.h"
#include "drift/CarSpec.h"
#include "drift/Vehicle.h"

DEFINE_LOG_CATEGORY_STATIC(LogDriftAudio, Log, All);

namespace
{
	constexpr uint32 kFresh = 4u;          // triple buffer: new params waiting

	drift::AudioParams ToCore(const FDriftAudioParams& P)
	{
		drift::AudioParams A;
		A.Rpm = P.Rpm;
		A.Throttle = P.Throttle;
		A.Load = P.Load;
		A.Gear = P.Gear;
		A.bLimiter = P.bLimiter;
		A.BoostBar = P.BoostBar;
		A.SpeedMs = P.SpeedMs;
		A.Cylinders = P.Cylinders;
		A.bTurbo = P.bTurbo;
		for (int32 I = 0; I < 12; ++I)
		{
			A.FiringOrder[I] = P.FiringOrder[I];
		}
		A.DisplacementL = P.DisplacementL;
		A.IdleRpm = P.IdleRpm;
		A.LimiterRpm = P.LimiterRpm;
		for (int32 I = 0; I < 4; ++I)
		{
			const FDriftAudioWheel& W = P.Wheels[I];
			drift::AudioWheel& B = A.Wheels[I];
			B.SlipRatio = W.SlipRatio;
			B.SlipAngle = W.SlipAngle;
			B.Load = W.Load;
			B.bOnRoad = W.bOnRoad;
			B.Pan = W.Pan;
		}
		return A;
	}

	drift::AudioConfig ToCore(const FDriftAudioConfig& C)
	{
		drift::AudioConfig A;
		A.bEnabled = C.bEnabled;
		A.MasterGain = C.MasterGain;
		A.EngineGain = C.EngineGain;
		A.IntakeGain = C.IntakeGain;
		A.ExhaustNoiseGain = C.ExhaustNoiseGain;
		A.TurboGain = C.TurboGain;
		A.BlowOffGain = C.BlowOffGain;
		A.CrackleGain = C.CrackleGain;
		A.GearWhineGain = C.GearWhineGain;
		A.TyreGain = C.TyreGain;
		A.SquealGain = C.SquealGain;
		A.ScrubGain = C.ScrubGain;
		A.OffRoadGain = C.OffRoadGain;
		A.RoadGain = C.RoadGain;
		A.Cylinders = C.Cylinders;
		A.LimiterHz = C.LimiterHz;
		A.ExhaustResonanceHz = C.ExhaustResonanceHz;
		A.ExhaustResonance2Hz = C.ExhaustResonance2Hz;
		A.TurboMinHz = C.TurboMinHz;
		A.TurboMaxHz = C.TurboMaxHz;
		A.TurboRefBar = C.TurboRefBar;
		A.BlowOffMinBar = C.BlowOffMinBar;
		A.TyreSlipThreshold = C.TyreSlipThreshold;
		A.TyreSlipFull = C.TyreSlipFull;
		A.TyreRefLoad = C.TyreRefLoad;
		A.SquealHz = C.SquealHz;
		A.TyreStereoWidth = C.TyreStereoWidth;
		return A;
	}
}

// --- Params / config ---------------------------------------------------------------

FDriftAudioParams FDriftAudioParams::FromVehicle(const drift::Vehicle& V)
{
	FDriftAudioParams P;
	const double CarRpm = V.Rpm();
	const double Thr = FMath::Clamp(V.in.throttle, 0.0, 1.0);
	P.Rpm = static_cast<float>(CarRpm);
	P.Throttle = static_cast<float>(Thr);
	// Load = engine torque now / full-throttle torque at this rpm: negative on the overrun.
	const double Full = V.EngineTorque(CarRpm, 1.0);
	P.Load = Full > 1.0 ? static_cast<float>(FMath::Clamp(V.EngineTorque(CarRpm, Thr) / Full, -1.0, 1.0)) : 0.f;
	P.Gear = V.Gear();
	P.bLimiter = Thr > 0.3 && CarRpm >= V.Spec().limiter_rpm * 0.985;
	P.BoostBar = static_cast<float>(FMath::Max(0.0, V.Boost()));
	P.SpeedMs = static_cast<float>(V.Speed());
	const drift::CarSpec& Spec = V.Spec();
	P.Cylinders = Spec.cylinders;
	P.bTurbo = Spec.turbo;
	for (int32 I = 0; I < 12; ++I)
	{
		P.FiringOrder[I] = 0;
	}
	for (size_t I = 0; I < Spec.firing_order.size() && I < 12; ++I)
	{
		P.FiringOrder[I] = Spec.firing_order[I];
	}
	P.DisplacementL = static_cast<float>(Spec.displacement_l);
	P.IdleRpm = static_cast<float>(Spec.idle_rpm);
	P.LimiterRpm = static_cast<float>(Spec.limiter_rpm);
	for (int32 I = 0; I < 4; ++I)
	{
		const drift::WheelState& W = V.Wheel(I);
		FDriftAudioWheel& A = P.Wheels[I];
		A.SlipRatio = static_cast<float>(W.slip_ratio);
		A.SlipAngle = static_cast<float>(W.slip_angle);
		A.Load = W.contact ? static_cast<float>(FMath::Max(0.0, W.fz)) : 0.f;
		A.bOnRoad = drift::GetSurfaceInfo(W.surface).road;
		A.Pan = W.left ? -1.f : 1.f;
	}
	return P;
}

FDriftAudioParams FDriftAudioParams::FromRemote(float InRpm, int32 InGear, float InSpeedMs)
{
	FDriftAudioParams P;
	P.Rpm = InRpm;
	P.Gear = InGear;
	P.SpeedMs = InSpeedMs;
	// Off idle a remote car is most likely on the gas (drifting); at idle it is coasting.
	const float OnGas = FMath::SmoothStep(1200.f, 2500.f, InRpm);
	P.Throttle = 0.7f * OnGas;
	P.Load = FMath::Lerp(-0.1f, 0.6f, OnGas);
	P.BoostBar = 0.5f * OnGas;
	P.bTurbo = true;
	for (int32 I = 0; I < 4; ++I)
	{
		P.Wheels[I].Pan = (I % 2 == 0) ? -1.f : 1.f;   // FL, FR, RL, RR; Load 0 = quiet
	}
	return P;
}

void FDriftAudioConfig::Load()
{
	if (!GConfig)
	{
		return;
	}
	const TCHAR* S = TEXT("DriftAudio");
	GConfig->GetBool(S, TEXT("Enabled"), bEnabled, GGameIni);
	GConfig->GetFloat(S, TEXT("MasterGain"), MasterGain, GGameIni);
	GConfig->GetFloat(S, TEXT("EngineGain"), EngineGain, GGameIni);
	GConfig->GetFloat(S, TEXT("IntakeGain"), IntakeGain, GGameIni);
	GConfig->GetFloat(S, TEXT("ExhaustNoiseGain"), ExhaustNoiseGain, GGameIni);
	GConfig->GetFloat(S, TEXT("TurboGain"), TurboGain, GGameIni);
	GConfig->GetFloat(S, TEXT("BlowOffGain"), BlowOffGain, GGameIni);
	GConfig->GetFloat(S, TEXT("CrackleGain"), CrackleGain, GGameIni);
	GConfig->GetFloat(S, TEXT("GearWhineGain"), GearWhineGain, GGameIni);
	GConfig->GetFloat(S, TEXT("TyreGain"), TyreGain, GGameIni);
	GConfig->GetFloat(S, TEXT("SquealGain"), SquealGain, GGameIni);
	GConfig->GetFloat(S, TEXT("ScrubGain"), ScrubGain, GGameIni);
	GConfig->GetFloat(S, TEXT("OffRoadGain"), OffRoadGain, GGameIni);
	GConfig->GetFloat(S, TEXT("RoadGain"), RoadGain, GGameIni);
	GConfig->GetInt(S, TEXT("Cylinders"), Cylinders, GGameIni);
	GConfig->GetFloat(S, TEXT("LimiterHz"), LimiterHz, GGameIni);
	GConfig->GetFloat(S, TEXT("ExhaustResonanceHz"), ExhaustResonanceHz, GGameIni);
	GConfig->GetFloat(S, TEXT("ExhaustResonance2Hz"), ExhaustResonance2Hz, GGameIni);
	GConfig->GetFloat(S, TEXT("TurboMinHz"), TurboMinHz, GGameIni);
	GConfig->GetFloat(S, TEXT("TurboMaxHz"), TurboMaxHz, GGameIni);
	GConfig->GetFloat(S, TEXT("TurboRefBar"), TurboRefBar, GGameIni);
	GConfig->GetFloat(S, TEXT("BlowOffMinBar"), BlowOffMinBar, GGameIni);
	GConfig->GetFloat(S, TEXT("TyreSlipThreshold"), TyreSlipThreshold, GGameIni);
	GConfig->GetFloat(S, TEXT("TyreSlipFull"), TyreSlipFull, GGameIni);
	GConfig->GetFloat(S, TEXT("TyreRefLoad"), TyreRefLoad, GGameIni);
	GConfig->GetFloat(S, TEXT("SquealHz"), SquealHz, GGameIni);
	GConfig->GetFloat(S, TEXT("TyreStereoWidth"), TyreStereoWidth, GGameIni);

	// Keep the DSP in a sane range whatever the ini says.
	Cylinders = FMath::Clamp(Cylinders, 1, 12);
	LimiterHz = FMath::Clamp(LimiterHz, 2.f, 40.f);
	TurboRefBar = FMath::Max(TurboRefBar, 0.1f);
	TyreSlipThreshold = FMath::Clamp(TyreSlipThreshold, 0.f, 1.f);
	TyreSlipFull = FMath::Max(TyreSlipFull, TyreSlipThreshold + 0.01f);
	TyreRefLoad = FMath::Max(TyreRefLoad, 100.f);
	TyreStereoWidth = FMath::Clamp(TyreStereoWidth, 0.f, 1.f);
}

// --- Component -------------------------------------------------------------------

UDriftEngineSynth::UDriftEngineSynth(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	NumChannels = 2;
	bAutoActivate = false;
}

bool UDriftEngineSynth::Init(int32& SampleRate)
{
	// Called from Start() (game thread) before the audio thread renders anything.
	NumChannels = 2;
	Renderer.Init(SampleRate);
	UE_LOG(LogDriftAudio, Log, TEXT("%s: procedural engine/tyre audio at %d Hz (engine model: cylinders/firing order/pulses/harmonics)"), *GetName(), SampleRate);
	return true;
}

bool UDriftEngineSynth::StartSound(bool bLocalCar)
{
	if (bStartTried)
	{
		return IsPlaying();
	}
	bStartTried = true;
	FDriftAudioConfig C;
	C.Load();
	if (!C.bEnabled)
	{
		UE_LOG(LogDriftAudio, Log, TEXT("[DriftAudio] Enabled=False: no car sound"));
		return false;
	}
	Cfg = C;   // not rendering yet
	if (bLocalCar)
	{
		// The driver hears their own car in stereo, whatever the camera does.
		bAllowSpatialization = false;
	}
	else
	{
		bAllowSpatialization = true;
		bOverrideAttenuation = true;
		AttenuationOverrides.bAttenuate = true;
		AttenuationOverrides.bSpatialize = true;
		AttenuationOverrides.AttenuationShapeExtents = FVector(500.f, 0.f, 0.f);   // full level within 5 m
		AttenuationOverrides.FalloffDistance = 15000.f;                             // silent at 155 m
	}
	Start();
	return IsPlaying();
}

void UDriftEngineSynth::SetParams(const FDriftAudioParams& P)
{
	Slots[WriteSlot] = P;
	WriteSlot = Middle.exchange(WriteSlot | kFresh, std::memory_order_acq_rel) & 3u;
}

void UDriftEngineSynth::ReloadConfig()
{
	FDriftAudioConfig C;
	C.Load();
	SynthCommand([this, C]() { Cfg = C; });
}

int32 UDriftEngineSynth::OnGenerateAudio(float* OutAudio, int32 NumSamples)
{
	if (Middle.load(std::memory_order_relaxed) & kFresh)
	{
		ReadSlot = Middle.exchange(ReadSlot, std::memory_order_acq_rel) & 3u;
	}
	const int32 Channels = FMath::Max(NumChannels, 1);
	const drift::AudioParams P = ToCore(Slots[ReadSlot]);
	const drift::AudioConfig C = ToCore(Cfg);
	Renderer.Render(P, C, OutAudio, NumSamples / Channels, Channels);
	return NumSamples;
}
