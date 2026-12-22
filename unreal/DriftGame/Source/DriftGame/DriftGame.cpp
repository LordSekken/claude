#include "Modules/ModuleManager.h"
#include "Misc/Paths.h"
#include "Containers/StringConv.h"
#include "drift/Vehicle.h"

// Loads the tunable [DriftSurface] section from Config/DefaultGame.ini once at startup.
class FDriftGameModule : public FDefaultGameModuleImpl
{
public:
	virtual void StartupModule() override
	{
		FDefaultGameModuleImpl::StartupModule();
		const FString Path = FPaths::ProjectConfigDir() / TEXT("DefaultGame.ini");
		drift::ResetSurfaceModel();
		drift::LoadSurfaceIni(TCHAR_TO_UTF8(*Path));
	}
};

IMPLEMENT_PRIMARY_GAME_MODULE(FDriftGameModule, DriftGame, "DriftGame");
