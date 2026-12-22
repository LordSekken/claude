// One instanced-mesh actor per foliage species: build_track_level.py spawns these and fills the
// InstancedStaticMeshComponent from the track's foliage_points.json (Drift Lab's FoliageScatter).
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DriftFoliage.generated.h"

class UInstancedStaticMeshComponent;

UCLASS()
class DRIFTGAME_API ADriftFoliageActor : public AActor
{
	GENERATED_BODY()

public:
	ADriftFoliageActor();

	UPROPERTY(VisibleAnywhere, Category = "Drift")
	TObjectPtr<UInstancedStaticMeshComponent> Instances;
};
