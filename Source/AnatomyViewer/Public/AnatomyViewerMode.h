#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "GameFramework/PlayerController.h"
#include "AnatomyViewerMode.generated.h"

struct FAnatomyViewerRuntime;

UCLASS()
class ANATOMYVIEWER_API AAnatomyViewerHud : public AHUD
{
    GENERATED_BODY()

    void DrawHUD() override;
};

UCLASS()
class ANATOMYVIEWER_API AAnatomyViewerController : public APlayerController
{
    GENERATED_BODY()

public:
    AAnatomyViewerController();
    ~AAnatomyViewerController() override;
    void BeginPlay() override;
    void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    void PlayerTick(float DeltaTime) override;
    bool InputKey(const FInputKeyEventArgs& Params) override;

    FAnatomyViewerRuntime* GetViewer() const { return Viewer.Get(); }

private:
    struct FRuntimeDeleter
    {
        void operator()(FAnatomyViewerRuntime* Runtime) const;
    };

    TUniquePtr<FAnatomyViewerRuntime, FRuntimeDeleter> Viewer;
};

UCLASS()
class ANATOMYVIEWER_API AAnatomyViewerMode : public AGameModeBase
{
    GENERATED_BODY()

public:
    AAnatomyViewerMode();
};
