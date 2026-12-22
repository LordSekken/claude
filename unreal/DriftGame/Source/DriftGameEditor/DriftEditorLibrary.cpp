#include "DriftEditorLibrary.h"

#include "MaterialEditingLibrary.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpression.h"
#include "SceneTypes.h"

bool UDriftEditorLibrary::ConnectWorldPositionOffset(UMaterial* Material, UMaterialExpression* Expression)
{
	if (!Material || !Expression)
	{
		return false;
	}
	return UMaterialEditingLibrary::ConnectMaterialProperty(Expression, FString(), MP_WorldPositionOffset);
}
