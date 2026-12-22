#include "DriftRacingLine.h"

#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

DEFINE_LOG_CATEGORY_STATIC(LogDriftLine, Log, All);

bool FDriftRacingLine::Load(const FString& JsonPath)
{
	Pos.Reset();
	Speed.Reset();
	if (!FPaths::FileExists(JsonPath))
	{
		UE_LOG(LogDriftLine, Verbose, TEXT("No racing line at %s"), *JsonPath);
		return false;
	}
	FString Text;
	TSharedPtr<FJsonObject> Root;
	if (!FFileHelper::LoadFileToString(Text, *JsonPath) || !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid())
	{
		UE_LOG(LogDriftLine, Warning, TEXT("Racing line %s could not be read"), *JsonPath);
		return false;
	}
	const TArray<TSharedPtr<FJsonValue>>* Rows = nullptr;
	if (!Root->TryGetArrayField(TEXT("points"), Rows) || !Rows)
	{
		UE_LOG(LogDriftLine, Warning, TEXT("Racing line %s has no points"), *JsonPath);
		return false;
	}
	Root->TryGetBoolField(TEXT("closed"), bClosed);
	for (const TSharedPtr<FJsonValue>& Row : *Rows)
	{
		const TArray<TSharedPtr<FJsonValue>>* C = nullptr;
		if (!Row.IsValid() || !Row->TryGetArray(C) || !C || C->Num() < 3)
		{
			continue;
		}
		// Rows are [x, y, z, speed] in the exported glTF frame (Godot: +X right, +Y up, -Z forward), which is
		// DriftCore's frame turned 90 degrees by the Unreal glTF import: (x, y, z) -> (z, y, -x).
		const double X = (*C)[0]->AsNumber(), Y = (*C)[1]->AsNumber(), Z = (*C)[2]->AsNumber();
		Pos.Add(drift::Vec3(Z, Y, -X));
		Speed.Add(C->Num() > 3 ? static_cast<float>((*C)[3]->AsNumber()) : 0.f);
	}
	if (Pos.Num() < 4)
	{
		UE_LOG(LogDriftLine, Warning, TEXT("Racing line %s has only %d usable points"), *JsonPath, Pos.Num());
		Pos.Reset();
		Speed.Reset();
		return false;
	}
	LengthM = 0.0;
	for (int32 I = 1; I < Pos.Num(); ++I)
	{
		LengthM += (Pos[I] - Pos[I - 1]).Length();
	}
	if (bClosed)
	{
		LengthM += (Pos[0] - Pos.Last()).Length();
	}
	float Lo = Speed[0], Hi = Speed[0];
	for (const float V : Speed)
	{
		Lo = FMath::Min(Lo, V);
		Hi = FMath::Max(Hi, V);
	}
	UE_LOG(LogDriftLine, Log, TEXT("Racing line loaded: %d points, %.0f m, %s, speed %.0f-%.0f km/h (%s)"), Pos.Num(), LengthM, bClosed ? TEXT("closed") : TEXT("open"),
		Lo * 3.6f, Hi * 3.6f, *JsonPath);
	return true;
}

int32 FDriftRacingLine::Wrap(int32 I) const
{
	const int32 N = Pos.Num();
	return bClosed ? ((I % N) + N) % N : FMath::Clamp(I, 0, N - 1);
}

int32 FDriftRacingLine::Nearest(const drift::Vec3& P, double& OutDistance) const
{
	int32 Best = 0;
	double BestD2 = TNumericLimits<double>::Max();
	for (int32 I = 0; I < Pos.Num(); ++I)
	{
		const drift::Vec3 D = Pos[I] - P;
		const double D2 = D.x * D.x + D.y * D.y + D.z * D.z;
		if (D2 < BestD2)
		{
			BestD2 = D2;
			Best = I;
		}
	}
	OutDistance = FMath::Sqrt(BestD2);
	return Best;
}

int32 FDriftRacingLine::Track(const drift::Vec3& P, int32 Hint, double& OutDistance) const
{
	constexpr int32 Window = 25;
	int32 Best = Wrap(Hint);
	double BestD2 = TNumericLimits<double>::Max();
	for (int32 K = -Window; K <= Window; ++K)
	{
		const int32 I = Wrap(Best + K);
		const drift::Vec3 D = Pos[I] - P;
		const double D2 = D.x * D.x + D.y * D.y + D.z * D.z;
		if (D2 < BestD2)
		{
			BestD2 = D2;
			Best = I;
		}
	}
	OutDistance = FMath::Sqrt(BestD2);
	if (OutDistance > 40.0)   // lost it (spun far off, teleported): search everywhere
	{
		return Nearest(P, OutDistance);
	}
	return Best;
}

drift::Vec3 FDriftRacingLine::DirectionAt(int32 I) const
{
	const drift::Vec3 D = Pos[Wrap(I + 1)] - Pos[Wrap(I - 1)];
	const double L = D.Length();
	return L > 1e-6 ? D * (1.0 / L) : drift::Vec3(0, 0, -1);
}
