#include "AnatomyButtonLabel.h"
#include "AnatomyLanguage.h"
#include "AnatomyRuntime.h"

#include "Framework/MultiBox/MultiBoxBuilder.h"
#include "Styling/CoreStyle.h"
#include "Widgets/Colors/SColorBlock.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SComboButton.h"
#include "Widgets/Input/SSlider.h"
#include "Widgets/Input/SSpinBox.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SSeparator.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SOverlay.h"
#include "Widgets/Text/STextBlock.h"

namespace
{
class SAnatomySidebar : public SBorder
{
public:
    FReply OnMouseButtonDown(const FGeometry&, const FPointerEvent&) override { return FReply::Handled(); }
    FReply OnMouseWheel(const FGeometry&, const FPointerEvent&) override { return FReply::Handled(); }
};

TSharedRef<SButton> Button(const FText& Label, TFunction<void()> Action)
{
    return SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(8, 5))
        .OnClicked_Lambda([Action = MoveTemp(Action)]() { Action(); return FReply::Handled(); })
        [ FitButtonLabel(SNew(STextBlock).Text(Label)) ];
}

TSharedRef<STextBlock> Heading(const TCHAR* Label)
{
    return SNew(STextBlock).Text(LocalText(Label))
        .Font(FCoreStyle::GetDefaultFontStyle(FName(TEXT("Bold")), 12)).ColorAndOpacity(FLinearColor(.76, .85, .91));
}

FText LightLabel(int32 Index)
{
    return LocalText(FString::Printf(TEXT("光源 %d"), Index + 1));
}

TSharedRef<SWidget> LightNumber(const TCHAR* Label, float Minimum, float Maximum, float Step,
    TFunction<float()> Read, TFunction<void(float)> Write)
{
    return SNew(SHorizontalBox)
        + SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 7, 0)
        [ SNew(SBox).WidthOverride(101.f)[ SNew(STextBlock).Text(LocalText(Label)) ] ]
        + SHorizontalBox::Slot().FillWidth(1.f)
        [
            SNew(SSpinBox<float>).MinValue(Minimum).MaxValue(Maximum)
            .MinSliderValue(Minimum).MaxSliderValue(Maximum).Delta(Step).MaxFractionalDigits(0)
            .Value_Lambda([Read = MoveTemp(Read)] { return Read(); })
            .OnValueChanged_Lambda([Write = MoveTemp(Write)](float Value) { Write(Value); })
        ];
}
}

TSharedRef<SWidget> FAnatomyViewerRuntime::BuildPanel()
{
    auto languageMenu = SNew(SComboButton)
        .OnGetMenuContent_Lambda([this]{
            FMenuBuilder menu(true,nullptr);
            for(int i=0;i<4;++i)
                menu.AddMenuEntry(LocalText(AnatomyLanguageName(i)),FText(),FSlateIcon(),
                    FUIAction(FExecuteAction::CreateLambda([this,i]{ SetAnatomyLanguage(i,true); bRefreshPanel=true; })));
            return menu.MakeWidget();
        })
        .ButtonContent()[SNew(STextBlock).Text_Lambda([]{return LocalText(AnatomyLanguageName(CurrentAnatomyLanguage()));})];
    auto discName = [this](int i) {
        const auto name=i==0 ? Tr(TEXT("主切面")) : FString::Printf(TEXT("%s %d"),*Tr(TEXT("切面")),i);
        return LocalText(name + (Discs[i].Mode==EAnatomySectionMode::Off ? Tr(TEXT(" · 关闭")) : Tr(TEXT(" · 启用"))));
    };
    auto discs = SNew(SVerticalBox)
        + SVerticalBox::Slot().AutoHeight()[SNew(SComboButton)
            .OnGetMenuContent_Lambda([this,discName] {
                FMenuBuilder menu(true,nullptr);
                for(int i=0;i<Discs.Num();++i)
                    menu.AddMenuEntry(discName(i),FText(),FSlateIcon(),
                        FUIAction(FExecuteAction::CreateLambda([this,i]{SelectDisc(i);SetCutGuideVisible(true);})));
                return menu.MakeWidget();
            }).ButtonContent()[SNew(STextBlock).Text_Lambda([this,discName]{return discName(SelectedDisc);})]]
        + SVerticalBox::Slot().AutoHeight().Padding(0,4)[SNew(SHorizontalBox)
            + SHorizontalBox::Slot().FillWidth(1.f)[Button(LocalText(TEXT("新增切面")),[this]{AddDisc();})]
            + SHorizontalBox::Slot().FillWidth(1.f)[SNew(SButton).HAlign(HAlign_Fill)
                .IsEnabled_Lambda([this]{return SelectedDisc!=0;})
                .OnClicked_Lambda([this]{RemoveDisc();return FReply::Handled();})
                [FitButtonLabel(SNew(STextBlock).Text(LocalText(TEXT("删除切面"))))]]]
        + SVerticalBox::Slot().AutoHeight()[SNew(STextBlock).Text_Lambda([this]{
            const auto& Disc = Discs[SelectedDisc];
            if (Disc.bUnlimited) return LocalText(TEXT("范围 · 无限平面"));
            return LocalText(FString::Printf(TEXT("圆盘半径 %.1f cm"), Disc.RadiusCm));})]
        + SVerticalBox::Slot().AutoHeight()[SNew(SSlider).MinValue(.5f).MaxValue(200.f).StepSize(.1f)
            .Visibility_Lambda([this]{return Discs[SelectedDisc].bUnlimited ? EVisibility::Collapsed : EVisibility::Visible;})
            .Value_Lambda([this]{return float(Discs[SelectedDisc].RadiusCm);})
            .OnValueChanged_Lambda([this](float cm){SetDiscRadius(cm);})];
    auto Scenes = SNew(SVerticalBox);
    for (int32 Index = 0; Index < Data.Scenes.Num(); ++Index)
    {
        Scenes->AddSlot().AutoHeight().Padding(0, 2)
        [
            Button(LocalText(Data.Scenes[Index].Label), [this, Index] { SwitchScene(Index); })
        ];
    }

    auto Layers = SNew(SVerticalBox);
    for (const auto& Layer : Data.Layers)
    {
        if (ApproxFillLayers.Contains(Layer.Id)) continue;
        const FString Id = Layer.Id;
        Layers->AddSlot().AutoHeight().Padding(3, 2)
        [
            SNew(SCheckBox)
            .IsChecked_Lambda([this, Id] { return LayerVisibility.FindRef(Id) ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
            .OnCheckStateChanged_Lambda([this, Id](ECheckBoxState Value) { SetLayer(Id, Value == ECheckBoxState::Checked); })
            [ SNew(STextBlock).Text(LocalText(Layer.Label)) ]
        ];
    }

    auto AxisRow = SNew(SHorizontalBox);
    for (int32 Axis = 0; Axis < 3; ++Axis)
    {
        AxisRow->AddSlot().FillWidth(1.f).Padding(0, 1, 5, 1)
        [
            SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(8, 5))
            .OnClicked_Lambda([this, Axis] { SetAxis(Axis); return FReply::Handled(); })
            [
                FitButtonLabel(SNew(STextBlock).Text_Lambda([this, Axis] {
                    const FString Label = FString::Chr(TCHAR('X' + Axis));
                    return LocalText(bEnabled && GetActiveAxis() == Axis ? Label + Tr(TEXT(" · 当前")) : Label);
                }))
            ]
        ];
    }

    auto Rotation = SNew(SVerticalBox)
        + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)
        [ Heading(TEXT("切面旋转（°）")) ];
    for (int32 Axis = 0; Axis < 3; ++Axis)
    {
        Rotation->AddSlot().AutoHeight().Padding(0, 0, 0, 3)
        [
            SNew(SHorizontalBox)
            + SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0)
            [
                SNew(SBox).WidthOverride(18.f)
                [ SNew(STextBlock).Text(LocalText(FString::Chr(TCHAR('X' + Axis)))) ]
            ]
            + SHorizontalBox::Slot().FillWidth(1.f).VAlign(VAlign_Center).Padding(0, 0, 5, 0)
            [
                SNew(SSpinBox<float>).MinValue(-180.f).MaxValue(180.f)
                .MinSliderValue(-180.f).MaxSliderValue(180.f).Delta(.5f).MaxFractionalDigits(1)
                .ToolTipText(LocalText(Axis == 2 ?
                    TEXT("绕人体 Z 轴旋转。水平切面需先用 X 或 Y 倾斜。") : TEXT("绕人体坐标轴旋转。可横向拖动或点击输入角度。")))
                .Value_Lambda([this, Axis] { return GetAngle(Axis); })
                .OnValueChanged_Lambda([this, Axis](float Degrees) { SetAngle(Axis, Degrees); })
                .OnValueCommitted_Lambda([this, Axis](float Degrees, ETextCommit::Type) { SetAngle(Axis, Degrees); })
            ]
            + SHorizontalBox::Slot().AutoWidth()
            [ Button(LocalText(TEXT("复位")), [this, Axis] { SetAngle(Axis, 0.f); }) ]
        ];
    }

    auto QualityRow = SNew(SHorizontalBox);
    const TCHAR* Presets[] = {TEXT("兼容"), TEXT("标准"), TEXT("光追")};
    for (int32 Preset = 0; Preset < 3; ++Preset)
    {
        auto Control = Button(LocalText(Presets[Preset]), [this, Preset] { SetQuality(Preset); });
        Control->SetEnabled(Preset != 2 || bRayTracingAvailable);
        QualityRow->AddSlot().FillWidth(1.f).Padding(0, 0, 4, 0)
        [
            Control
        ];
    }

    const auto LightProperty = [this](float FAnatomyCustomLight::* Member, float Default) {
        return [this, Member, Default] {
            const FAnatomyCustomLight* Light = GetCustomLight();
            return Light ? Light->*Member : Default;
        };
    };
    const auto LightType = [this](bool bSpot, const TCHAR* Label) {
        return SNew(SCheckBox)
            .IsChecked_Lambda([this, bSpot] {
                const auto* Light = GetCustomLight();
                return Light && Light->bSpot == bSpot ? ECheckBoxState::Checked : ECheckBoxState::Unchecked;
            })
            .OnCheckStateChanged_Lambda([this, bSpot](ECheckBoxState State) {
                if (State == ECheckBoxState::Checked && GetCustomLight()) SetCustomLightSpot(bSpot);
            })
            [ SNew(STextBlock).Text(LocalText(Label)) ];
    };
    auto ColorFields = SNew(SHorizontalBox);
    const TCHAR* Channels[] = {TEXT("R"), TEXT("G"), TEXT("B")};
    for (int32 Channel = 0; Channel < 3; ++Channel)
    {
        ColorFields->AddSlot().FillWidth(1.f).Padding(0, 0, Channel == 2 ? 0.f : 6.f, 0)
        [
            SNew(SHorizontalBox)
            + SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0)
            [ SNew(STextBlock).Text(LocalText(Channels[Channel])) ]
            + SHorizontalBox::Slot().FillWidth(1.f)
            [
                SNew(SSpinBox<int32>).MinValue(0).MaxValue(255).MinSliderValue(0).MaxSliderValue(255).Delta(1)
                .Value_Lambda([this, Channel] {
                    const auto* Light = GetCustomLight();
                    const FColor Color = Light ? Light->Color.ToFColorSRGB() : FColor::White;
                    const int32 Values[] = {Color.R, Color.G, Color.B};
                    return Values[Channel];
                })
                .OnValueChanged_Lambda([this, Channel](int32 Value) {
                    if (const auto* Light = GetCustomLight())
                    {
                        FLinearColor Color = Light->Color;
                        Color.Component(Channel) = FLinearColor(FColor(static_cast<uint8>(Value), 0, 0)).R;
                        SetCustomLightColor(Color);
                    }
                })
            ]
        ];
    }

    auto CustomLights = SNew(SVerticalBox)
        + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 5)
        [ Heading(TEXT("自定义光源")) ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)
        [
            SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(8, 5))
            .OnClicked_Lambda([this] { ToggleLightPlacement(); return FReply::Handled(); })
            [
                FitButtonLabel(SNew(STextBlock).Text_Lambda([this] {
                    return LocalText(IsPlacingLight() ? TEXT("退出放置（Esc）") : TEXT("添加光源"));
                }))
            ]
        ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 6)
        [
            SNew(SComboButton)
            .Visibility_Lambda([this] { return GetCustomLightCount() > 0 ? EVisibility::Visible : EVisibility::Collapsed; })
            .OnGetMenuContent_Lambda([this] {
                FMenuBuilder Menu(true, nullptr);
                for (int32 Index = 0; Index < GetCustomLightCount(); ++Index)
                {
                    Menu.AddMenuEntry(LightLabel(Index), FText::GetEmpty(), FSlateIcon(),
                        FUIAction(FExecuteAction::CreateLambda([this, Index] { SelectCustomLight(Index); }),
                            FCanExecuteAction(), FIsActionChecked::CreateLambda([this, Index] { return GetSelectedCustomLight() == Index; })),
                        NAME_None, EUserInterfaceActionType::RadioButton);
                }
                return Menu.MakeWidget();
            })
            .ButtonContent()
            [
                SNew(STextBlock).Text_Lambda([this] {
                    const int32 Index = GetSelectedCustomLight();
                    return Index == INDEX_NONE ? LocalText(TEXT("选择光源")) : LightLabel(Index);
                })
            ]
        ]
        + SVerticalBox::Slot().AutoHeight()
        [
            SNew(SVerticalBox)
            .Visibility_Lambda([this] { return GetCustomLight() ? EVisibility::Visible : EVisibility::Collapsed; })
            + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 5)
            [
                SNew(SHorizontalBox)
                + SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 12, 0)
                [
                    SNew(SCheckBox)
                    .IsChecked_Lambda([this] {
                        const auto* Light = GetCustomLight();
                        return Light && Light->bEnabled ? ECheckBoxState::Checked : ECheckBoxState::Unchecked;
                    })
                    .OnCheckStateChanged_Lambda([this](ECheckBoxState State) { SetCustomLightEnabled(State == ECheckBoxState::Checked); })
                    [ SNew(STextBlock).Text(LocalText(TEXT("启用"))) ]
                ]
                + SHorizontalBox::Slot().AutoWidth().Padding(0, 0, 9, 0)[ LightType(false, TEXT("点光灯")) ]
                + SHorizontalBox::Slot().AutoWidth()[ LightType(true, TEXT("聚光灯")) ]
            ]
            + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 3)
            [ LightNumber(TEXT("亮度（lm）"), 0.f, 10000.f, 10.f,
                LightProperty(&FAnatomyCustomLight::Intensity, 600.f), [this](float Value) { SetCustomLightIntensity(Value); }) ]
            + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 3)
            [ LightNumber(TEXT("高度（cm）"), 5.f, 800.f, 1.f,
                LightProperty(&FAnatomyCustomLight::Height, 180.f), [this](float Value) { SetCustomLightHeight(Value); }) ]
            + SVerticalBox::Slot().AutoHeight().Padding(0, 3, 0, 3)
            [
                SNew(SHorizontalBox)
                + SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 8, 0)
                [ SNew(STextBlock).Text(LocalText(TEXT("灯光颜色（sRGB）"))) ]
                + SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
                [
                    SNew(SColorBlock).Size(FVector2D(24., 13.))
                    .Color_Lambda([this] { const auto* Light = GetCustomLight(); return Light ? Light->Color : FLinearColor::White; })
                ]
            ]
            + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)[ ColorFields ]
            + SVerticalBox::Slot().AutoHeight()
            [
                SNew(SVerticalBox)
                .Visibility_Lambda([this] {
                    const auto* Light = GetCustomLight();
                    return Light && Light->bSpot ? EVisibility::Visible : EVisibility::Collapsed;
                })
                + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 3)
                [ LightNumber(TEXT("方位角（°）"), -180.f, 180.f, 1.f, LightProperty(&FAnatomyCustomLight::Yaw, 0.f),
                    [this](float Value) { if (const auto* Light = GetCustomLight()) SetCustomLightAngles(Value, Light->Pitch); }) ]
                + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 3)
                [ LightNumber(TEXT("俯仰角（°）"), -90.f, 90.f, 1.f, LightProperty(&FAnatomyCustomLight::Pitch, -65.f),
                    [this](float Value) { if (const auto* Light = GetCustomLight()) SetCustomLightAngles(Light->Yaw, Value); }) ]
                + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 3)
                [ LightNumber(TEXT("外锥角（°）"), 4.f, 80.f, 1.f, LightProperty(&FAnatomyCustomLight::Cone, 38.f),
                    [this](float Value) { SetCustomLightCone(Value); }) ]
            ]
            + SVerticalBox::Slot().AutoHeight().Padding(0, 2, 0, 0)
            [ Button(LocalText(TEXT("删除所选光源")), [this] { DeleteCustomLight(); }) ]
        ];

    FString VersionStamp;
    FFileHelper::LoadFileToString(VersionStamp, *(FPaths::Combine(FPlatformProcess::BaseDir(), TEXT("anatomy-build.txt"))));
    VersionStamp.TrimStartAndEndInline();
    if (VersionStamp.IsEmpty())
    {
        FString ProjectVersion;
        GConfig->GetString(TEXT("/Script/EngineSettings.GeneralProjectSettings"), TEXT("ProjectVersion"), ProjectVersion, GGameIni);
        VersionStamp = ProjectVersion + TEXT(" · 开发构建");
    }
    return SNew(SOverlay).Visibility(EVisibility::SelfHitTestInvisible)
        + SOverlay::Slot().HAlign(HAlign_Left).VAlign(VAlign_Bottom).Padding(14, 0, 0, 11)
        [
            SNew(SVerticalBox).Visibility(EVisibility::HitTestInvisible)
            + SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Left).Padding(0, 0, 0, 5)
            [
                SNew(SBorder).Padding(FMargin(9, 5))
                .BorderBackgroundColor(FLinearColor(.03, .05, .07, .72))
                [
                    SNew(SVerticalBox)
                    + SVerticalBox::Slot().AutoHeight()
                    [
                        SNew(STextBlock).Text_Lambda([this] {
                            return LocalText(IsPlacingLight() ? TEXT("中键拖动旋转 · Shift + 中键平移 · 滚轮缩放 · F 复位") :
                                TEXT("左键或中键拖动旋转 · Shift + 中键平移 · 滚轮缩放 · F 复位"));
                        })
                    ]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 2, 0, 0)
                    [
                        SNew(STextBlock).Text_Lambda([this] {
                            return LocalText(IsPlacingLight() ? TEXT("放置中：地面按住左键，向上拖定高度后松开 · Esc 退出") :
                                TEXT("添加光源：地面按住左键，上拖定高后松开 · Esc 退出"));
                        })
                        .ColorAndOpacity_Lambda([this] {
                            return FSlateColor(IsPlacingLight() ? FLinearColor(.58, .87, 1.f) : FLinearColor(.83, .88, .91));
                        })
                    ]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 2, 0, 0)
                    [
                        SNew(STextBlock)
                        .Visibility_Lambda([this] { return IsCutGuideVisible() && !IsPlacingLight() ?
                            EVisibility::HitTestInvisible : EVisibility::Collapsed; })
                        .Text(LocalText(TEXT("切面手柄 · 左键沿彩环拖动旋转 · 拖箭头移动")))
                        .ColorAndOpacity(FLinearColor(.58, .87, 1.))
                    ]
                ]
            ]
            + SVerticalBox::Slot().AutoHeight().HAlign(HAlign_Left)
            [
                SNew(STextBlock).Visibility(EVisibility::HitTestInvisible)
                .Text(LocalText(TEXT("伯劳医学")))
                .Font(FCoreStyle::GetDefaultFontStyle(FName(TEXT("Regular")), 9))
                .ColorAndOpacity(FLinearColor(.85, .85, .85, .20))
            ]
        ]
        + SOverlay::Slot().HAlign(HAlign_Right).VAlign(VAlign_Bottom).Padding(0, 0, 345, 12)
        [
            SNew(STextBlock).Visibility(EVisibility::HitTestInvisible)
            .Text(FText::FromString(VersionStamp))
            .Font(FCoreStyle::GetDefaultFontStyle(FName(TEXT("Regular")), 10))
            .ColorAndOpacity(FLinearColor(.88f, .90f, .93f, .48f))
            .ShadowOffset(FVector2D(1., 1.))
            .ShadowColorAndOpacity(FLinearColor(0.f, 0.f, 0.f, .62f))
        ]
        + SOverlay::Slot().HAlign(HAlign_Right).VAlign(VAlign_Fill).Padding(0, 12, 12, 12)
        [
            SNew(SBox).WidthOverride(320)
            [
                SNew(SAnatomySidebar).Padding(14).BorderBackgroundColor(FLinearColor(.028, .047, .062, .94))
                [
                    SNew(SVerticalBox)
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 7) [ Heading(TEXT("女性解剖检查器")) ]
                    + SVerticalBox::Slot().AutoHeight().Padding(0,0,0,4)[languageMenu]
                    + SVerticalBox::Slot().AutoHeight()
                    [
                        SNew(STextBlock).Text_Lambda([this] {
                            const FString Scene = Data.Scenes.IsValidIndex(SceneIndex) ? Data.Scenes[SceneIndex].Label : FString();
                            return LocalText(Scene);
                        })
                    ]
                    + SVerticalBox::Slot().FillHeight(1.f).Padding(0, 8, 0, 0)
                    [
                        SNew(SScrollBox)
                        + SScrollBox::Slot()[ Scenes ]
                        + SScrollBox::Slot().Padding(0, 9, 0, 0)[ BuildPosePanel() ]
                        + SScrollBox::Slot().Padding(0, 7, 0, 2)
                        [
                            SNew(STextBlock).Text_Lambda([this] {
                                return bInspectionView ? LocalText(TEXT("无场景灯光")) :
                                    LocalText(FString::Printf(TEXT("场景灯光 · %d%%"), FMath::RoundToInt(LightingMultiplier() * 100.f)));
                            })
                        ]
                        + SScrollBox::Slot()
                        [
                            SNew(SBox).MinDesiredHeight(22.f)
                            [
                                SNew(SSlider).Value_Lambda([this] { return Lighting; })
                                .IsEnabled_Lambda([this] { return !bInspectionView; })
                                .OnValueChanged_Lambda([this](float Value) { SetLighting(Value); })
                            ]
                        ]
                        + SScrollBox::Slot().Padding(0, 4, 0, 0)
                        [
                            SNew(SCheckBox)
                            .IsChecked_Lambda([this] { return bSkinEdgeTransmission ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
                            .OnCheckStateChanged_Lambda([this](ECheckBoxState State) { SetSkinEdgeTransmission(State == ECheckBoxState::Checked); })
                            .ToolTipText(LocalText(TEXT("模拟侧光和逆光穿过皮肤轮廓的效果。")))
                            [ SNew(STextBlock).Text(LocalText(TEXT("皮肤边缘透光"))) ]
                        ]
                        + SScrollBox::Slot().Padding(0, 5, 0, 2)
                        [
                            SNew(STextBlock).Text_Lambda([this] {
                                return LocalText(FString::Printf(TEXT("透光强度 · %d%%"),
                                    FMath::RoundToInt(SkinEdgeTransmissionStrength * 100.f)));
                            })
                        ]
                        + SScrollBox::Slot()
                        [
                            SNew(SBox).MinDesiredHeight(22.f)
                            [
                                SNew(SSlider).MaxValue(MaxSkinEdgeStrength).StepSize(.01f)
                                .IsEnabled_Lambda([this] { return bSkinEdgeTransmission; })
                                .Value_Lambda([this] { return SkinEdgeTransmissionStrength; })
                                .OnValueChanged_Lambda([this](float Value) { SetSkinEdgeTransmissionStrength(Value); })
                            ]
                        ]
                        + SScrollBox::Slot().Padding(0, 5, 0, 2)
                        [
                            SNew(STextBlock).Text_Lambda([this] {
                                return LocalText(FString::Printf(TEXT("透光宽度比例 · %d%%"),
                                    FMath::RoundToInt(SkinEdgeWidthRatio * 100.f)));
                            })
                        ]
                        + SScrollBox::Slot()
                        [
                            SNew(SBox).MinDesiredHeight(22.f)
                            [
                                SNew(SSlider).MinValue(MinSkinEdgeWidth).StepSize(.01f)
                                .IsEnabled_Lambda([this] { return bSkinEdgeTransmission; })
                                .Value_Lambda([this] { return SkinEdgeWidthRatio; })
                                .OnValueChanged_Lambda([this](float Value) { SetSkinEdgeWidthRatio(Value); })
                                .ToolTipText(LocalText(TEXT("按局部轮廓调节。100% 对应试调时选定的宽度。")))
                            ]
                        ]
                        + SScrollBox::Slot().Padding(0, 10) [ SNew(SSeparator) ]
                        + SScrollBox::Slot()[ CustomLights ]
                        + SScrollBox::Slot().Padding(0, 10) [ SNew(SSeparator) ]
                        + SScrollBox::Slot()
                        [
                            SNew(STextBlock).Text_Lambda([this] {
                                if (!bEnabled) return LocalText(TEXT("切面已关闭"));
                                const int32 Axis = GetActiveAxis();
                                const FString Direction = Axis == INDEX_NONE ? FString(TEXT("斜切")) : FString::Chr(TCHAR('X' + Axis));
                                const FString Mode = SectionMode == EAnatomySectionMode::Split ? TEXT("分开") : TEXT("剖切");
                                return FText::FromString(Tr(Mode) + TEXT(" · ") + Tr(Direction));
                            })
                        ]
                        + SScrollBox::Slot().Padding(0, 6) [ discs ]
                        + SScrollBox::Slot().Padding(0, 6) [ AxisRow ]
                        + SScrollBox::Slot()
                        [
                            SNew(SHorizontalBox)
                            + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
                            [ Button(LocalText(TEXT("隐藏一侧")), [this] { SetSectionMode(EAnatomySectionMode::Cut); }) ]
                            + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
                            [ Button(LocalText(TEXT("分开")), [this] { SetSectionMode(EAnatomySectionMode::Split); }) ]
                            + SHorizontalBox::Slot().FillWidth(1.f)
                            [ Button(LocalText(TEXT("关闭")), [this] { SetSectionMode(EAnatomySectionMode::Off); }) ]
                        ]
                        + SScrollBox::Slot().Padding(0, 7, 0, 2)
                        [
                            SNew(SButton).HAlign(HAlign_Fill).VAlign(VAlign_Center)
                            .ContentPadding(FMargin(10, 10))
                            .ButtonColorAndOpacity_Lambda([this] {
                                return FSlateColor(IsCutGuideVisible() ?
                                    FLinearColor(.14, .54, .66) : FLinearColor(.30, .40, .46));
                            })
                            .OnClicked_Lambda([this] {
                                SetCutGuideVisible(!IsCutGuideVisible());
                                return FReply::Handled();
                            })
                            .ToolTipText(LocalText(TEXT("显示半透明切面。拖彩色圆环绕切面当前的轴旋转，拖箭头沿人体轴移动。")))
                            [
                                FitButtonLabel(SNew(STextBlock).Font(FCoreStyle::GetDefaultFontStyle(FName(TEXT("Bold")), 15))
                                .Text_Lambda([this] {
                                    return LocalText(IsCutGuideVisible() ? TEXT("显示切面　开") : TEXT("显示切面　关"));
                                }))
                            ]
                        ]
                        + SScrollBox::Slot().Padding(0, 5, 0, 0)
                        [
                            SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(8, 5))
                            .IsEnabled_Lambda([this] { return bEnabled; })
                            .OnClicked_Lambda([this] {
                                ChangePlane({-Plane.normal.x, -Plane.normal.y, -Plane.normal.z}, -Plane.offset);
                                return FReply::Handled();
                            })
                            [ FitButtonLabel(SNew(STextBlock).Text(LocalText(TEXT("翻转保留侧")))) ]
                        ]
                        + SScrollBox::Slot().Padding(0, 5, 0, 0)
                        [
                            SNew(SVerticalBox).Visibility_Lambda([this] {
                                return SectionMode == EAnatomySectionMode::Split ? EVisibility::Visible : EVisibility::Collapsed;
                            })
                            + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 2)
                            [ SNew(STextBlock).Text_Lambda([this] { return LocalText(FString::Printf(TEXT("分开距离 %.1f cm"), SplitGap)); }) ]
                            + SVerticalBox::Slot().AutoHeight()
                            [ SNew(SSlider).Value_Lambda([this] { return float(SplitGap / MaxSplitGap); }).OnValueChanged_Lambda([this](float Value) { SetSplitGap(Value); }) ]
                        ]
                        + SScrollBox::Slot().Padding(0, 8, 0, 2)
                        [
                            SNew(STextBlock).Text_Lambda([this] {
                                const int32 Axis = GetActiveAxis();
                                if (Axis == 2)
                                    return LocalText(FString::Printf(TEXT("沿法线移动 · Z 高度 %.1f cm"), 100. * Plane.offset / Plane.normal.z));
                                if (Axis != INDEX_NONE)
                                {
                                    const double Sign = Axis == 0 ? Plane.normal.x : Plane.normal.y;
                                    return LocalText(FString::Printf(TEXT("沿法线移动 · %c 位置 %.1f cm"), TCHAR('X' + Axis), 100. * Plane.offset / Sign));
                                }
                                return LocalText(FString::Printf(TEXT("沿法线移动 · 偏移 %+.1f cm"), 100. * Plane.offset));
                            })
                        ]
                        + SScrollBox::Slot()
                        [
                            SNew(SSlider).Value_Lambda([this] {
                                const auto Range = SectionRange();
                                return float(FMath::Clamp((Plane.offset - Range.X) / (Range.Y - Range.X), 0., 1.));
                            }).OnValueChanged_Lambda([this](float Value) {
                                const auto Range = SectionRange();
                                SetCutOffset(FMath::Lerp(Range.X, Range.Y, double(Value)));
                            })
                        ]
                        + SScrollBox::Slot().Padding(0, 7, 0, 0)
                        [
                            SNew(SCheckBox)
                            .Visibility(ApproxFillLayers.IsEmpty() ? EVisibility::Collapsed : EVisibility::Visible)
                            .IsChecked_Lambda([this] { return bShowApproxFill ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
                            .OnCheckStateChanged_Lambda([this](ECheckBoxState Value) { SetApproxFill(Value == ECheckBoxState::Checked); })
                            .ToolTipText(LocalText(TEXT("在切口内侧补绘缺失的脂肪、筋膜和疏松结缔组织，保留可识别的管腔。骨髓随骨骼层显示。")))
                            [ SNew(STextBlock).Text(LocalText(TEXT("近似填充（示意）"))) ]
                        ]
                        + SScrollBox::Slot().Padding(0, 5, 0, 0)
                        [
                            SNew(SCheckBox)
                            .IsChecked_Lambda([this] { return bSmoothSection ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
                            .OnCheckStateChanged_Lambda([this](ECheckBoxState Value) { SetSectionSmooth(Value == ECheckBoxState::Checked); })
                            .ToolTipText(LocalText(TEXT("开启后保持平面。关闭后仅让切面边缘呈浅凸弧，保留原有外形和切口轮廓。")))
                            [ SNew(STextBlock).Text(LocalText(TEXT("切面平滑"))) ]
                        ]
                        + SScrollBox::Slot().Padding(0, 5, 0, 0)
                        [
                            SNew(SCheckBox)
                            .IsEnabled_Lambda([this] { return Pose.Rig.IsValid(); })
                            .IsChecked_Lambda([this] { return CutAttachment ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
                            .OnCheckStateChanged_Lambda([this](ECheckBoxState Value) { SetCutFollowPose(Value == ECheckBoxState::Checked); })
                            .ToolTipText(LocalText(TEXT("跟随当前选中的关节。未选关节时跟随骨盆。重新勾选可更换跟随部位。")))
                            [ SNew(STextBlock).Text_Lambda([this] {
                                return CutAttachment && Pose.Rig ?
                                    FText::Format(LocalText(TEXT("切面跟随 · {0}")), Pose.Rig->Bones[CutAttachment->Bone].Label()) :
                                    LocalText(TEXT("切面跟随人体"));
                            }) ]
                        ]
                        + SScrollBox::Slot().Padding(0, 7, 0, 0) [ Rotation ]
                        + SScrollBox::Slot().Padding(0, 7)
                        [
                            SNew(SHorizontalBox)
                            + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
                            [ Button(LocalText(TEXT("复位视角")), [this] { ResetCamera(); }) ]
                            + SHorizontalBox::Slot().FillWidth(1.f)
                            [ Button(LocalText(TEXT("复位剖切")), [this] { SetAxis(2, false); }) ]
                        ]
                        + SScrollBox::Slot().Padding(0, 7) [ SNew(SSeparator) ]
                        + SScrollBox::Slot()[ Heading(TEXT("解剖层")) ]
                        + SScrollBox::Slot().Padding(0, 4) [ Layers ]
                    ]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 6) [ SNew(SSeparator) ]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 0, 0, 4)
                    [
                        SNew(STextBlock).Text_Lambda([this] {
                            if (bAutoQuality) return LocalText(TEXT("正在检测本机画质…"));
                            return LocalText(Quality == 2 ? TEXT("当前画质 · 光追") : Quality == 1 ? TEXT("当前画质 · 标准") : TEXT("当前画质 · 兼容"));
                        })
                    ]
                    + SVerticalBox::Slot().AutoHeight() [ QualityRow ]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 4)
                    [ Button(LocalText(TEXT("重新检测")), [this] { DetectQuality(); }) ]
                    + SVerticalBox::Slot().AutoHeight().Padding(0, 4)
                    [ SNew(STextBlock).AutoWrapText(true).Text_Lambda([this] { return LocalText(Status); }) ]
                ]
            ]
        ];
}
#include "HAL/PlatformProcess.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
