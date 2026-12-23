// Racing-line rubber overlay for the road material.
// DriftCore keeps a world-space field of rubber laid by sliding tyres (more grip) and loose marbles thrown
// off line (less grip). This uploads a low-resolution texture of that field (R = rubber, G = marbles) to the
// road material once every quarter second, only when the field changed, and maps it onto the road with the
// road components' world bounds. Cheap: one 512 x 512 texture and a few material instances.
#pragma once

#include "CoreMinimal.h"
#include "UObject/Object.h"
#include "DriftRubberMap.generated.h"

class UTexture2D;
class UMaterialInstanceDynamic;
class UWorld;

UCLASS()
class DRIFTGAME_API UDriftRubberMap : public UObject
{
	GENERATED_BODY()

public:
	/** Finds the road material instances in the level and creates the overlay texture for them. */
	void Initialize(UWorld* World);
	/** Rebuilds and uploads the overlay texture when the DriftCore rubber field changed (at most 4 Hz). */
	void Update();
	bool IsActive() const { return Texture != nullptr && MIDs.Num() > 0; }

private:
	void RebuildTexture();

	UPROPERTY() TObjectPtr<UTexture2D> Texture;
	UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> MIDs;
	TArray<FColor> Pixels;
	TArray<float> RubberAcc;
	TArray<float> MarbleAcc;
	double MinX = 0.0, MinY = 0.0;
	double SizeX = 1.0, SizeY = 1.0;
	unsigned long long LastVersion = 0;
	double NextUpdate = 0.0;
	int32 Size = 512;
	int32 LastLoggedCells = -1;
	bool bHaveVersion = false;
};
