#include "DriftRubberMap.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Actor.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "drift/Vehicle.h"

DEFINE_LOG_CATEGORY_STATIC(LogDriftRubber, Log, All);

namespace
{
	constexpr int32 GRubberMapSize = 512;

	bool IsRoadMaterial(const UMaterialInterface* Mat)
	{
		return Mat && Mat->GetPathName().Contains(TEXT("/Game/DriftMaterials/M_Asphalt"));
	}
}

void UDriftRubberMap::Initialize(UWorld* World)
{
	Texture = nullptr;
	MIDs.Reset();
	Pixels.Reset();
	if (!World)
	{
		return;
	}
	FBox Bounds(ForceInit);
	TArray<TObjectPtr<UMaterialInstanceDynamic>> NewMids;
	for (TActorIterator<AActor> It(World); It; ++It)
	{
		AActor* Actor = *It;
		if (!Actor)
		{
			continue;
		}
		TInlineComponentArray<UStaticMeshComponent*> Comps(Actor);
		for (UStaticMeshComponent* Comp : Comps)
		{
			if (!Comp)
			{
				continue;
			}
			bool bRoad = false;
			for (int32 Slot = 0; Slot < Comp->GetNumMaterials(); ++Slot)
			{
				if (IsRoadMaterial(Comp->GetMaterial(Slot)))
				{
					bRoad = true;
					break;
				}
			}
			if (!bRoad)
			{
				continue;
			}
			if (Comp->GetStaticMesh())
			{
				Bounds += Comp->Bounds.GetBox();
			}
			for (int32 Slot = 0; Slot < Comp->GetNumMaterials(); ++Slot)
			{
				if (!IsRoadMaterial(Comp->GetMaterial(Slot)))
				{
					continue;
				}
				if (UMaterialInstanceDynamic* Mid = Comp->CreateDynamicMaterialInstance(Slot))
				{
					NewMids.Add(Mid);
				}
			}
		}
	}
	if (NewMids.Num() == 0 || !Bounds.IsValid)
	{
		return;
	}
	// Two metres of margin so blends near the map edge do not clamp.
	MinX = Bounds.Min.X - 200.0;
	MinY = Bounds.Min.Y - 200.0;
	SizeX = FMath::Max(Bounds.Max.X - Bounds.Min.X + 400.0, 100.0);
	SizeY = FMath::Max(Bounds.Max.Y - Bounds.Min.Y + 400.0, 100.0);
	Size = GRubberMapSize;

	Texture = UTexture2D::CreateTransient(Size, Size, PF_B8G8R8A8);
	if (!Texture)
	{
		return;
	}
	Texture->SRGB = false;
	Texture->Filter = TF_Bilinear;
	Texture->AddressX = TA_Clamp;
	Texture->AddressY = TA_Clamp;
	Texture->NeverStream = true;

	Pixels.Init(FColor(0, 0, 0, 255), Size * Size);
	RubberAcc.SetNumZeroed(Size * Size);
	MarbleAcc.SetNumZeroed(Size * Size);

	for (UMaterialInstanceDynamic* Mid : NewMids)
	{
		Mid->SetTextureParameterValue(TEXT("RubberMap"), Texture);
		Mid->SetVectorParameterValue(TEXT("RubberOrigin"), FLinearColor(static_cast<float>(MinX), static_cast<float>(MinY), 0.f, 1.f));
		Mid->SetVectorParameterValue(TEXT("RubberExtent"), FLinearColor(static_cast<float>(SizeX), static_cast<float>(SizeY), 1.f, 1.f));
	}
	MIDs = MoveTemp(NewMids);
	// Upload the empty (black) map once so the road samples a valid texture right away.
	RebuildTexture();
	bHaveVersion = false;
	LastLoggedCells = -1;
	UE_LOG(LogDriftRubber, Log, TEXT("Road rubber overlay ready: %d material slots, map covers %.0f x %.0f m (%d px)"),
		MIDs.Num(), SizeX / 100.0, SizeY / 100.0, Size);
}

void UDriftRubberMap::Update()
{
	if (!IsActive())
	{
		return;
	}
	const double Now = FPlatformTime::Seconds();
	const unsigned long long Version = drift::RubberFieldVersion();
	if (bHaveVersion && Version == LastVersion)
	{
		return;
	}
	if (Now < NextUpdate)
	{
		return;
	}
	NextUpdate = Now + 0.25;
	LastVersion = Version;
	bHaveVersion = true;
	RebuildTexture();
}

void UDriftRubberMap::RebuildTexture()
{
	if (!Texture || Pixels.Num() != Size * Size)
	{
		return;
	}
	std::vector<drift::RubberCellSample> Cells;
	drift::RubberFieldCells(Cells);
	FMemory::Memzero(RubberAcc.GetData(), RubberAcc.Num() * sizeof(float));
	FMemory::Memzero(MarbleAcc.GetData(), MarbleAcc.Num() * sizeof(float));
	double MaxRubber = 0.0, MaxMarbles = 0.0;
	for (const drift::RubberCellSample& C : Cells)
	{
		MaxRubber = FMath::Max(MaxRubber, static_cast<double>(C.rubber));
		MaxMarbles = FMath::Max(MaxMarbles, static_cast<double>(C.marbles));
		// DriftCore cell centre (x right, z back, metres) -> Unreal world (X = -z * 100, Y = x * 100).
		const double UEX = -(C.iz + 0.5) * drift::kRubberCellSize * 100.0;
		const double UEY = (C.ix + 0.5) * drift::kRubberCellSize * 100.0;
		const double U = (UEX - MinX) / SizeX;
		const double V = (UEY - MinY) / SizeY;
		if (U < 0.0 || U > 1.0 || V < 0.0 || V > 1.0)
		{
			continue;
		}
		const double PX = U * Size - 0.5;
		const double PY = V * Size - 0.5;
		const int32 X0 = FMath::FloorToInt(static_cast<float>(PX));
		const int32 Y0 = FMath::FloorToInt(static_cast<float>(PY));
		const double TX = PX - X0;
		const double TY = PY - Y0;
		auto Splat = [&](int32 X, int32 Y, double W)
		{
			if (X < 0 || X >= Size || Y < 0 || Y >= Size || W <= 0.0)
			{
				return;
			}
			const int32 Idx = Y * Size + X;
			RubberAcc[Idx] += static_cast<float>(C.rubber * W);
			MarbleAcc[Idx] += static_cast<float>(C.marbles * W);
		};
		Splat(X0, Y0, (1.0 - TX) * (1.0 - TY));
		Splat(X0 + 1, Y0, TX * (1.0 - TY));
		Splat(X0, Y0 + 1, (1.0 - TX) * TY);
		Splat(X0 + 1, Y0 + 1, TX * TY);
	}
	for (int32 I = 0; I < Pixels.Num(); ++I)
	{
		const uint8 R8 = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt(FMath::Min(RubberAcc[I], 1.f) * 255.f), 0, 255));
		const uint8 G8 = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt(FMath::Min(MarbleAcc[I], 1.f) * 255.f), 0, 255));
		if (R8 != Pixels[I].R || G8 != Pixels[I].G)
		{
			Pixels[I] = FColor(R8, G8, 0, 255);
		}
	}
	if (Texture->GetPlatformData() && Texture->GetPlatformData()->Mips.Num() > 0)
	{
		FTexture2DMipMap& Mip = Texture->GetPlatformData()->Mips[0];
		void* Data = Mip.BulkData.Lock(LOCK_READ_WRITE);
		if (Data)
		{
			FMemory::Memcpy(Data, Pixels.GetData(), Pixels.Num() * sizeof(FColor));
		}
		Mip.BulkData.Unlock();
		Texture->UpdateResource();
	}
	const int32 NCells = static_cast<int32>(Cells.size());
	if (NCells > 0 && (LastLoggedCells < 0 || FMath::Abs(NCells - LastLoggedCells) > 200))
	{
		LastLoggedCells = NCells;
		UE_LOG(LogDriftRubber, Log, TEXT("Road rubber overlay: %d cells (max rubber %.2f, max marbles %.2f)"), NCells, MaxRubber, MaxMarbles);
	}
}
