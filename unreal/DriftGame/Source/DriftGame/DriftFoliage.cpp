#include "DriftFoliage.h"

#include "Components/InstancedStaticMeshComponent.h"

ADriftFoliageActor::ADriftFoliageActor()
{
	PrimaryActorTick.bCanEverTick = false;
	Instances = CreateDefaultSubobject<UInstancedStaticMeshComponent>(TEXT("Instances"));
	RootComponent = Instances;
	Instances->SetMobility(EComponentMobility::Movable);
	Instances->SetCollisionProfileName(TEXT("NoCollision"));
	Instances->SetCanEverAffectNavigation(false);
}
