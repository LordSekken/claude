// Procedural car sound: engine from drift::EngineModel (DriftCore: cylinder
// pulses, firing order, crank torque, harmonic orders) synthesized into
// exhaust/intake/turbo/crackle/limiter, plus per-wheel tyre and road sound.
// No samples. The game thread hands UDriftEngineSynth a small
// FDriftAudioParams every frame (lock-free triple buffer) and the audio render
// thread synthesizes it in OnGenerateAudio through drift::AudioRenderer.
// Gains come from [DriftAudio] in DefaultGame.ini.
#pragma once

#include <atomic>

#include "CoreMinimal.h"
#include "Components/SynthComponent.h"
#include "drift/AudioSynth.h"
#include "DriftAudio.generated.h"

namespace drift { class Vehicle; }

/** One tyre, as the sound needs it. */
struct FDriftAudioWheel
{
	float SlipRatio = 0.f;
	float SlipAngle = 0.f;     // rad
	float Load = 0.f;          // N; 0 = in the air
	bool bOnRoad = true;       // false: gravel/grass/dirt/sand -> rumble instead of squeal
	float Pan = 0.f;           // -1 left .. +1 right
};

/** What the synth needs from the car, sent once a game frame. */
struct FDriftAudioParams
{
	float Rpm = 0.f;
	float Throttle = 0.f;      // 0..1
	float Load = 0.f;          // -1 (engine braking) .. 1 (full torque)
	int32 Gear = 0;            // -1 R, 0 N, 1..
	bool bLimiter = false;     // rev limiter cutting fuel
	float BoostBar = 0.f;      // turbo boost, bar (gauge)
	float SpeedMs = 0.f;
	int32 Cylinders = 4;       // from the car spec
	bool bTurbo = false;
	int32 FiringOrder[12] = {1, 3, 4, 2, 0, 0, 0, 0, 0, 0, 0, 0};   // 1-based cylinder numbers in firing sequence
	float DisplacementL = 2.f;
	float IdleRpm = 900.f;
	float LimiterRpm = 7500.f;
	FDriftAudioWheel Wheels[4];

	/** The local car, straight from DriftCore (also valid on the Chrono backend). */
	static FDriftAudioParams FromVehicle(const drift::Vehicle& V);
	/** Other players' cars: only rpm/gear/speed are replicated, so throttle is a guess and the tyres are quiet. */
	static FDriftAudioParams FromRemote(float InRpm, int32 InGear, float InSpeedMs);
};

/** [DriftAudio] in DefaultGame.ini. Gains are linear (1 = default level, 0 = off). */
struct FDriftAudioConfig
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
	int32 Cylinders = 4;               // fallback; local cars use their spec's cylinder count
	float LimiterHz = 16.f;            // fuel-cut bounce rate on the limiter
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

	/** Game thread. Missing keys keep the defaults above. */
	void Load();
};

/**
 * Engine + tyre sound of one car. Add as a component, call StartSound once the
 * car knows whether it is the local player's, then SetParams every game frame.
 */
UCLASS(ClassGroup = Drift, meta = (BlueprintSpawnableComponent))
class DRIFTGAME_API UDriftEngineSynth : public USynthComponent
{
	GENERATED_BODY()

public:
	UDriftEngineSynth(const FObjectInitializer& ObjectInitializer);

	/**
	 * Game thread. Reads [DriftAudio] and starts playing (once; later calls just
	 * return whether it plays). Local car: 2D stereo (tyres panned by side).
	 * Remote cars: spatialized at this component with distance falloff.
	 * False if disabled in config or there is no audio device (server, -nosound).
	 */
	bool StartSound(bool bLocalCar);

	/** Game thread, every frame. Never blocks; the audio thread takes the newest. */
	void SetParams(const FDriftAudioParams& P);

	/** Game thread: re-read [DriftAudio] and hand it to the audio thread. */
	void ReloadConfig();

protected:
	virtual bool Init(int32& SampleRate) override;
	virtual int32 OnGenerateAudio(float* OutAudio, int32 NumSamples) override;

private:
	// Triple buffer: game thread writes Slots[WriteSlot], audio thread reads
	// Slots[ReadSlot], Middle swaps between them (bit 2 = fresh data waiting).
	FDriftAudioParams Slots[3];
	std::atomic<uint32> Middle{1};
	uint32 WriteSlot = 0;          // game thread only
	uint32 ReadSlot = 2;           // audio thread only

	FDriftAudioConfig Cfg;         // audio thread after Start (changed via SynthCommand)
	drift::AudioRenderer Renderer; // audio thread
	bool bStartTried = false;
};
