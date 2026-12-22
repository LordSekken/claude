// Editor-only helpers for Scripts/build_foliage.py and Scripts/build_track_level.py.
#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "DriftEditorLibrary.generated.h"

class UMaterial;
class UMaterialExpression;

UCLASS()
class DRIFTGAMEEDITOR_API UDriftEditorLibrary : public UBlueprintFunctionLibrary
{
	GENERATED_BODY()

public:
	/** Connects a material expression to World Position Offset. EMaterialProperty::MP_WorldPositionOffset is
	 *  UMETA(Hidden), so the Material Editing Library's Python enum cannot reach it. */
	UFUNCTION(BlueprintCallable, Category = "DriftEditor")
	static bool ConnectWorldPositionOffset(UMaterial* Material, UMaterialExpression* Expression);
};
