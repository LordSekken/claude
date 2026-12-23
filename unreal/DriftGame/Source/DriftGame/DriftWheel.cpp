#include "DriftWheel.h"

#include "Common/UdpSocketBuilder.h"
#include "Interfaces/IPv4/IPv4Address.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/Paths.h"
#include "SocketSubsystem.h"
#include "Sockets.h"

DEFINE_LOG_CATEGORY_STATIC(LogDriftWheel, Log, All);

namespace
{
	constexpr int32 HelperPort = 47811;
	constexpr int32 GamePort = 47812;

	TSharedRef<FInternetAddr> HelperAddr()
	{
		TSharedRef<FInternetAddr> Addr = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->CreateInternetAddr();
		Addr->SetIp(FIPv4Address(127, 0, 0, 1).Value);
		Addr->SetPort(HelperPort);
		return Addr;
	}
}

void FDriftWheelMapping::Load()
{
	const TCHAR* S = TEXT("DriftWheel");
	GConfig->GetInt(S, TEXT("SteerAxis"), SteerAxis, GGameIni);
	GConfig->GetInt(S, TEXT("ThrottleAxis"), ThrottleAxis, GGameIni);
	GConfig->GetInt(S, TEXT("BrakeAxis"), BrakeAxis, GGameIni);
	GConfig->GetInt(S, TEXT("ClutchAxis"), ClutchAxis, GGameIni);
	GConfig->GetFloat(S, TEXT("RotationDeg"), RotationDeg, GGameIni);
	GConfig->GetBool(S, TEXT("PedalsInverted"), bPedalsInverted, GGameIni);
	GConfig->GetInt(S, TEXT("ShiftUpButton"), ShiftUp, GGameIni);
	GConfig->GetInt(S, TEXT("ShiftDownButton"), ShiftDown, GGameIni);
	GConfig->GetInt(S, TEXT("HandbrakeButton"), Handbrake, GGameIni);
	GConfig->GetInt(S, TEXT("CameraButton"), Camera, GGameIni);
	GConfig->GetInt(S, TEXT("ResetButton"), Reset, GGameIni);
	GConfig->GetInt(S, TEXT("SpawnButton"), ResetToSpawn, GGameIni);
	GConfig->GetInt(S, TEXT("FfbUpButton"), FfbUp, GGameIni);
	GConfig->GetInt(S, TEXT("FfbDownButton"), FfbDown, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbDeadzone"), FfbDeadzone, GGameIni);
	GConfig->GetInt(S, TEXT("FirstGearButton"), FirstGearButton, GGameIni);
	GConfig->GetInt(S, TEXT("ReverseButton"), ReverseButton, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbGain"), FfbGain, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbMinForce"), FfbMinForce, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbDynamicDamping"), FfbDynamicDamping, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbRoad"), FfbRoad, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbKerb"), FfbKerb, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbSlip"), FfbSlip, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbAbs"), FfbAbs, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbSteerFall"), FfbSteerFall, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbSteerFallStart"), FfbSteerFallStart, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbFilter"), FfbFilter, GGameIni);
	GConfig->GetFloat(S, TEXT("FfbGamma"), FfbGamma, GGameIni);
	GConfig->GetString(S, TEXT("FfbPostLut"), FfbPostLut, GGameIni);
	GConfig->GetBool(S, TEXT("FfbInvert"), bFfbInvert, GGameIni);
	GConfig->GetBool(S, TEXT("Trace"), bTrace, GGameIni);
}

void FDriftWheel::Start()
{
	Map.Load();
	Rx = FUdpSocketBuilder(TEXT("DriftWheelRx")).AsNonBlocking().AsReusable()
		.BoundToAddress(FIPv4Address(127, 0, 0, 1)).BoundToPort(GamePort).Build();
	Tx = FUdpSocketBuilder(TEXT("DriftWheelTx")).AsNonBlocking().Build();
	if (!Rx)
	{
		StatusText = FString::Printf(TEXT("Wheel: port %d busy (is Drift Lab running?)"), GamePort);
	}
	// Next to the game's binaries with SDL3.dll: the project's Binaries/Win64 in
	// the editor, the exe's folder in a packaged game.
	FString Exe = FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectDir(), TEXT("Binaries/Win64/ffb_helper.exe")));
	if (!FPaths::FileExists(Exe))
	{
		Exe = FPaths::ConvertRelativePathToFull(FPaths::Combine(FPlatformProcess::BaseDir(), TEXT("ffb_helper.exe")));
	}
	if (!FPaths::FileExists(Exe))
	{
		StatusText = TEXT("Wheel: ffb_helper.exe missing from Binaries/Win64 (build it from drift-sim/native/ffb)");
		return;
	}
	const FString Args = FString::Printf(TEXT("--parent %u%s"), FPlatformProcess::GetCurrentProcessId(), Map.bTrace ? TEXT(" --trace") : TEXT(""));
	Helper = FPlatformProcess::CreateProc(*Exe, *Args, true, true, true, nullptr, 0, nullptr, nullptr);
	if (!Helper.IsValid())
	{
		StatusText = TEXT("Wheel: couldn't start ffb_helper.exe (blocked by antivirus?)");
	}
}

void FDriftWheel::Stop()
{
	if (Tx)
	{
		int32 Sent = 0;
		Tx->SendTo(reinterpret_cast<const uint8*>("DLQT"), 4, Sent, *HelperAddr());
	}
	for (FSocket** S : {&Rx, &Tx})
	{
		if (*S)
		{
			(*S)->Close();
			ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->DestroySocket(*S);
			*S = nullptr;
		}
	}
	if (Helper.IsValid())
	{
		FPlatformProcess::CloseProc(Helper);   // it quits on DLQT, or when we exit
	}
}

void FDriftWheel::Poll()
{
	PrevButtons = Buttons;
	if (!Rx)
	{
		return;
	}
	uint8 Buf[512];
	int32 Read = 0;
	uint32 Pending = 0;
	while (Rx->HasPendingData(Pending) && Rx->Recv(Buf, sizeof(Buf), Read) && Read >= 4)
	{
		if (FMemory::Memcmp(Buf, "DLIN", 4) == 0 && Read >= 8)
		{
			const int32 Na = FMath::Min<int32>(Buf[4], 8);
			if (Read < 8 + Na * 4 + 4)
			{
				continue;
			}
			NumAxes = Na;
			FMemory::Memcpy(Axes, Buf + 8, Na * 4);
			for (int32 A = 0; A < Na; ++A)
			{
				LiveAxes |= Axes[A] != 0.f ? (1u << A) : 0u;
			}
			FMemory::Memcpy(&Buttons, Buf + 8 + Na * 4, 4);
			LastInput = FPlatformTime::Seconds();
		}
		else if (FMemory::Memcmp(Buf, "DLST", 4) == 0)
		{
			const FString NewStatus(Read - 4, UTF8_TO_TCHAR(reinterpret_cast<const char*>(Buf + 4)));
			if (NewStatus != StatusText)
			{
				UE_LOG(LogDriftWheel, Log, TEXT("%s"), *NewStatus);
			}
			StatusText = NewStatus;
		}
	}
}

void FDriftWheel::SendForce(float Force, float Damper, float Spring, const FDriftVib* Vibs, int32 NumVibs, float MinScale)
{
	if (!Tx)
	{
		return;
	}
	// "DLFB" force(-1..1, +right) damper spring gain vib_amp vib_hz [count, count x (amp hz wave)]: the
	// helper smooths the force and synthesises the vibrations at 1 kHz. vib_amp/vib_hz carry the strongest
	// one for an older helper that only reads the first 28 bytes.
	constexpr int32 MaxVibs = 4;
	uint8 Buf[32 + MaxVibs * 12];
	FMemory::Memcpy(Buf, "DLFB", 4);
	// Optional deadzone compensation: |f| -> m + (1 - m) |f|, ramped in over the first 2 % so it can't chatter on
	// centre. Off by default: DriftCore applies AC/ACC's minimum-force floor (FfbMinForce) itself.
	{
		const float M = FMath::Clamp(Map.FfbDeadzone, 0.f, 0.3f) * FMath::Clamp(MinScale, 0.f, 1.f), A = FMath::Abs(Force);
		const float Lifted = A < 0.02f ? A * (M + (1.f - M) * 0.02f) / 0.02f : M + (1.f - M) * A;
		Force = FMath::Sign(Force) * FMath::Min(Lifted, 1.f);
	}
	NumVibs = Vibs ? FMath::Clamp(NumVibs, 0, MaxVibs) : 0;
	float StrongAmp = 0.f, StrongHz = 0.f;
	for (int32 I = 0; I < NumVibs; ++I)
	{
		if (Vibs[I].Amp > StrongAmp)
		{
			StrongAmp = Vibs[I].Amp;
			StrongHz = Vibs[I].Hz;
		}
	}
	// Helper gain 1: the force arrives with AC/ACC gain and curve already applied in DriftCore.
	const float Vals[6] = {FMath::Clamp(Map.bFfbInvert ? -Force : Force, -1.f, 1.f), FMath::Clamp(Damper, 0.f, 1.f), FMath::Clamp(Spring, 0.f, 1.f), 1.f,
		FMath::Clamp(StrongAmp, 0.f, 0.5f), FMath::Clamp(StrongHz, 0.f, 200.f)};
	FMemory::Memcpy(Buf + 4, Vals, sizeof(Vals));
	const int32 Count = NumVibs;
	FMemory::Memcpy(Buf + 28, &Count, 4);
	for (int32 I = 0; I < NumVibs; ++I)
	{
		const float V[2] = {FMath::Clamp(Vibs[I].Amp, 0.f, 0.5f), FMath::Clamp(Vibs[I].Hz, 0.f, 200.f)};
		FMemory::Memcpy(Buf + 32 + I * 12, V, 8);
		FMemory::Memcpy(Buf + 40 + I * 12, &Vibs[I].Wave, 4);
	}
	int32 Sent = 0;
	Tx->SendTo(Buf, 32 + NumVibs * 12, Sent, *HelperAddr());
}

void FDriftWheel::RunTest()
{
	if (Tx)
	{
		int32 Sent = 0;
		Tx->SendTo(reinterpret_cast<const uint8*>("DLTS"), 4, Sent, *HelperAddr());
	}
}
