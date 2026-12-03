#include "AnatomyViewerMode.h"
#include "AnatomyRuntime.h"

AAnatomyViewerMode::AAnatomyViewerMode()
{
    DefaultPawnClass = nullptr;
    PlayerControllerClass = AAnatomyViewerController::StaticClass();
    HUDClass = AAnatomyViewerHud::StaticClass();
}

void AAnatomyViewerHud::DrawHUD()
{
    Super::DrawHUD();
    if (auto* Controller = Cast<AAnatomyViewerController>(GetOwningPlayerController()))
        if (auto* Viewer = Controller->GetViewer(); Viewer && Canvas)
            Viewer->DrawPoseOverlay(*Canvas);
}

AAnatomyViewerController::AAnatomyViewerController() = default;
AAnatomyViewerController::~AAnatomyViewerController() = default;

void AAnatomyViewerController::FRuntimeDeleter::operator()(FAnatomyViewerRuntime* Runtime) const
{
    delete Runtime;
}

void AAnatomyViewerController::BeginPlay()
{
    Super::BeginPlay();
    if (IsLocalController())
    {
        Viewer.Reset(new FAnatomyViewerRuntime(*this));
        Viewer->Start();
    }
}

void AAnatomyViewerController::EndPlay(const EEndPlayReason::Type Reason)
{
    if (Viewer) Viewer->Stop();
    Viewer.Reset();
    Super::EndPlay(Reason);
}

void AAnatomyViewerController::PlayerTick(float DeltaTime)
{
    Super::PlayerTick(DeltaTime);
    if (Viewer) Viewer->Tick(DeltaTime);
}

bool AAnatomyViewerController::InputKey(const FInputKeyEventArgs& Params)
{
    if (Viewer && (Viewer->HandleLightPlacementInput(Params) || Viewer->HandlePoseInput(Params) ||
        Viewer->HandleCutGuideInput(Params))) return true;
    return Super::InputKey(Params);
}
