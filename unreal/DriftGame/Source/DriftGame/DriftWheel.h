// Steering wheel + force feedback through Drift Lab's helper (drift-sim/native/ffb):
// ffb_helper.exe (SDL3, DirectInput) reads the wheel and runs its force effects;
// this side starts it, receives its controls over UDP (localhost) and sends forces.
// Packets: "DLIN" controls in (port 47812), "DLST" status in, "DLFB" force out (47811).
#pragma once

#include "CoreMinimal.h"
#include "HAL/PlatformProcess.h"

class FSocket;

struct FDriftWheelMapping
{
	int32 SteerAxis = 0, ThrottleAxis = 1, BrakeAxis = 2, ClutchAxis = 3;
	float RotationDeg = 900.f;     // lock to lock
	bool bPedalsInverted = true;   // G920/G29: +1 released, -1 pressed
	int32 ShiftUp = 4, ShiftDown = 5, Handbrake = 0, Camera = 3, Reset = 2;
	int32 ResetToSpawn = 1;        // G920 B
	int32 FfbUp = 9, FfbDown = 8;  // wheel force +/- 10 % (G920 RSB / LSB)
	// Force feedback, same names and ranges as AC (controls.ini / ff_post_process.ini) and ACC (Controls
	// menu). DriftCore applies the chain (Vehicle::FfbConfig); these are the [DriftWheel] overrides.
	float FfbGain = 0.90f;           // AC FF_GAIN / ACC forceFeedbackGain, 0..1
	float FfbMinForce = 0.0f;        // AC MIN_FF / ACC minimumForceFeedback, 0..0.3 (floor for small forces; AC: 0)
	float FfbDynamicDamping = 0.0f;  // ACC dynamicDamping / AC gyro, 0..1 (AC: gyro off)
	float FfbRoad = 0.50f, FfbKerb = 0.20f, FfbSlip = 0.09f, FfbAbs = 0.21f;   // AC road / kerb / slip / ABS, 0..1
	float FfbSteerFall = 0.70f;      // measured AC drop at full lock (0 = none, 1 = force -> 0)
	float FfbSteerFallStart = 0.60f; // |steer| fraction of lock where the drop starts
	float FfbFilter = 0.04f;         // AC FILTER_FF, 0..0.9
	float FfbGamma = 1.0f;           // AC GAMMA post-process (used when no LUT file is loaded)
	FString FfbPostLut;              // AC ff_post_process LUT file (in|out lines); empty = gamma
	// Old helper-side deadzone lift (0 = off: DriftCore applies the AC/ACC minimum-force floor itself).
	float FfbDeadzone = 0.0f;
	int32 FirstGearButton = 12;    // H-shifter: gears 1..6 on consecutive buttons (-1 = none)
	int32 ReverseButton = 11;      // Driving Force Shifter on the Xbox G920: R comes first
	bool bFfbInvert = false;       // if the test pulls right first
	bool bTrace = false;           // helper logs forces + wheel angle to %TEMP%\DriftLab_ffb.log

	void Load();   // [DriftWheel] in Game.ini overrides the G920 defaults
};

/** One vibration for the helper to synthesise at 1 kHz (wave 0 sine, 1 sawtooth, 2 square). */
struct FDriftVib
{
	float Amp = 0.f, Hz = 0.f;
	int32 Wave = 0;
};

class FDriftWheel
{
public:
	~FDriftWheel() { Stop(); }

	void Start();
	void Stop();
	void Poll();
	// MinScale: 0..1 fade of the minimum-force lift (the car's low-speed fade, so a parked wheel doesn't buzz).
	void SendForce(float Force, float Damper, float Spring, const FDriftVib* Vibs = nullptr, int32 NumVibs = 0, float MinScale = 1.f);
	void RunTest();

	bool HasControls() const { return FPlatformTime::Seconds() - LastInput < 0.5; }
	float Axis(int32 I) const { return I >= 0 && I < NumAxes ? Axes[I] : 0.f; }
	/** DirectInput reports exactly 0 until the first real poll - mid-travel on a pedal. */
	bool AxisLive(int32 I) const { return I >= 0 && I < 8 && ((LiveAxes >> I) & 1u); }
	bool Button(int32 I) const { return I >= 0 && I < 32 && (Buttons >> I) & 1u; }
	bool Pressed(int32 I) const { return Button(I) && !((PrevButtons >> I) & 1u); }
	uint32 ButtonBits() const { return Buttons; }
	const FString& Status() const { return StatusText; }

	FDriftWheelMapping Map;

private:
	FSocket* Rx = nullptr;
	FSocket* Tx = nullptr;
	FProcHandle Helper;
	float Axes[8] = {};
	int32 NumAxes = 0;
	uint32 Buttons = 0, PrevButtons = 0;
	uint32 LiveAxes = 0;
	double LastInput = -100.0;
	FString StatusText = TEXT("Wheel: starting helper...");
};
