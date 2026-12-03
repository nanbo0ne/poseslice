#include "AnatomyButtonLabel.h"
#include "AnatomyLanguage.h"
#include "AnatomyRuntime.h"

#include "Framework/Application/SlateApplication.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SComboButton.h"
#include "Widgets/Input/SSlider.h"
#include "Widgets/Input/SSpinBox.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScrollBox.h"
#include "Widgets/Layout/SSeparator.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Text/STextBlock.h"

namespace
{
TSharedRef<SButton> PoseButton(const TCHAR* Label, TFunction<void()> Call)
{
    return SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(7, 5))
        .OnClicked_Lambda([Call = MoveTemp(Call)] { Call(); return FReply::Handled(); })
        [ FitButtonLabel(SNew(STextBlock).Text(LocalText(Label))) ];
}

void AddChoice(SVerticalBox& List, FText Label, TFunction<void()> Call)
{
    List.AddSlot().AutoHeight()
    [
        SNew(SButton).ContentPadding(FMargin(8, 4))
        .OnClicked_Lambda([Call = MoveTemp(Call)] {
            Call();
            FSlateApplication::Get().DismissAllMenus();
            return FReply::Handled();
        })
        [ FitButtonLabel(SNew(STextBlock).Text(Label), HAlign_Left) ]
    ];
}

TSharedRef<SWidget> Choices(const TSharedRef<SVerticalBox>& List)
{
    return SNew(SBox).MaxDesiredHeight(310.f)[ SNew(SScrollBox) + SScrollBox::Slot()[ List ] ];
}

int32 JointGroup(const FAnatomyRigBone& Bone)
{
    if (Bone.Id.Contains(TEXT("_twist_")) || Bone.Id.StartsWith(TEXT("patella_"))) return INDEX_NONE;
    const bool bRight = Bone.Id.EndsWith(TEXT("_r"));
    if (Bone.Region == TEXT("cranial") || Bone.Region == TEXT("cervical")) return 0;
    if (Bone.Region.StartsWith(TEXT("hand_")) && !Bone.Id.StartsWith(TEXT("hand_"))) return bRight ? 7 : 6;
    if (Bone.Region.StartsWith(TEXT("shoulder_")) || Bone.Region.StartsWith(TEXT("upperarm_")) ||
        Bone.Region.StartsWith(TEXT("forearm_")) || Bone.Region.StartsWith(TEXT("hand_"))) return bRight ? 3 : 2;
    if (Bone.Region.StartsWith(TEXT("thigh_")) || Bone.Region.StartsWith(TEXT("calf_")) ||
        Bone.Region.StartsWith(TEXT("foot_"))) return bRight ? 5 : 4;
    return 1;
}
}

TSharedRef<SWidget> FAnatomyViewerRuntime::BuildPosePanel()
{
    auto JointControls = SNew(SVerticalBox)
        .Visibility_Lambda([this] { return Pose.bMode ? EVisibility::Visible : EVisibility::Collapsed; });
    JointControls->AddSlot().AutoHeight().Padding(0, 5, 0, 2)
    [
        SNew(SCheckBox)
        .IsChecked_Lambda([this] { return Pose.bShowActionSkeleton ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
        .OnCheckStateChanged_Lambda([this](ECheckBoxState State) { Pose.bShowActionSkeleton = State == ECheckBoxState::Checked; })
        .ToolTipText(LocalText(TEXT("显示摆姿势时使用的关节连线。")))
        [ SNew(STextBlock).Text(LocalText(TEXT("显示动作骨架"))) ]
    ];
    JointControls->AddSlot().AutoHeight().Padding(0, 5, 0, 2)
    [
        SNew(STextBlock).AutoWrapText(true)
        .Text(LocalText(TEXT("拖蓝点移动手脚或骨盆。拖绿菱形调肘膝，手脚留在原位。点选关节后拖圆环旋转。")))
    ];
    JointControls->AddSlot().AutoHeight().Padding(0, 4)
    [
        SNew(SComboButton)
        .OnGetMenuContent_Lambda([this] {
            auto List = SNew(SVerticalBox);
            if (Pose.Rig)
            {
                const TCHAR* Groups[]{TEXT("头颈"), TEXT("躯干"), TEXT("左臂"), TEXT("右臂"),
                    TEXT("左腿"), TEXT("右腿"), TEXT("左手手指"), TEXT("右手手指")};
                for (int32 Group = 0; Group < UE_ARRAY_COUNT(Groups); ++Group)
                {
                    List->AddSlot().AutoHeight().Padding(8, 7, 8, 3)
                    [ SNew(STextBlock).Text(LocalText(Groups[Group])).ColorAndOpacity(FLinearColor(.56f, .75f, .9f)) ];
                    for (int32 Index = 0; Index < Pose.Rig->Bones.Num(); ++Index)
                    {
                        if (JointGroup(Pose.Rig->Bones[Index]) == Group)
                            AddChoice(*List, Pose.Rig->Bones[Index].Label(), [this, Index] {
                                SetPosePlaying(false);
                                Pose.SelectedBone = Index;
                                Pose.bRotateControls = true;
                            });
                    }
                }
            }
            return Choices(List);
        })
        .ButtonContent()
        [
            SNew(STextBlock).Text_Lambda([this] {
                return Pose.Rig && Pose.Rig->Bones.IsValidIndex(Pose.SelectedBone)
                    ? Pose.Rig->Bones[Pose.SelectedBone].Label() : LocalText(TEXT("选择关节"));
            })
        ]
    ];
    auto Angles = SNew(SHorizontalBox)
        .Visibility_Lambda([this] { return Pose.bRotateControls ? EVisibility::Visible : EVisibility::Collapsed; });
    const auto SelectedBone = [this]() -> const FAnatomyRigBone* {
        return Pose.Rig && Pose.Rig->Bones.IsValidIndex(Pose.SelectedBone) ? &Pose.Rig->Bones[Pose.SelectedBone] : nullptr;
    };
    for (int32 Axis = 0; Axis < 3; ++Axis)
    {
        const auto Limits = [SelectedBone, Axis](bool bLower) -> TOptional<float> {
            const FAnatomyRigBone* Bone = SelectedBone();
            if (!Bone) return {};
            if (Bone->Hinge.IsNearlyZero()) return bLower ? -Bone->MaxAngle : Bone->MaxAngle;
            if (Axis == 0) return bLower ? Bone->MinAngle : Bone->MaxAngle;
            return bLower ? -180.f : 180.f;
        };
        Angles->AddSlot().FillWidth(1.f).Padding(0, 0, 6, 0)
        [
            SNew(SHorizontalBox).Visibility_Lambda([SelectedBone, Axis] {
                const FAnatomyRigBone* Bone = SelectedBone();
                const bool bVisible = Bone && (Bone->Hinge.IsNearlyZero() || Axis == 0 ||
                    (Axis == 1 && Bone->Id.StartsWith(TEXT("forearm"))));
                return bVisible ? EVisibility::Visible : EVisibility::Collapsed;
            })
            + SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(0, 0, 4, 0)
            [
                SNew(STextBlock).Text_Lambda([SelectedBone, Axis] {
                    const FAnatomyRigBone* Bone = SelectedBone();
                    if (!Bone || Bone->Hinge.IsNearlyZero()) return LocalText(FString::Chr(TCHAR('X' + Axis)));
                    return LocalText(Axis == 0 ? TEXT("屈曲") : TEXT("前臂旋转"));
                })
            ]
            + SHorizontalBox::Slot().FillWidth(1.f)
            [
                SNew(SSpinBox<float>)
                .MinValue_Lambda([Limits] { return Limits(true); }).MaxValue_Lambda([Limits] { return Limits(false); })
                .MinSliderValue_Lambda([Limits] { return Limits(true); }).MaxSliderValue_Lambda([Limits] { return Limits(false); })
                .Delta(.5f).MaxFractionalDigits(1)
                .Value_Lambda([this, Axis] { return float(GetJointAngles()[Axis]); })
                .OnBeginSliderMovement_Lambda([this] {
                    SetPosePlaying(false);
                    SavePoseUndo();
                    Pose.bScrubbing = true;
                })
                .OnEndSliderMovement_Lambda([this](float) { Pose.bScrubbing = false; SettlePose(); })
                .OnValueChanged_Lambda([this, Axis](float Value) { if (Pose.bScrubbing) SetJointAngle(Axis, Value); })
                .OnValueCommitted_Lambda([this, Axis](float Value, ETextCommit::Type Commit) {
                    if (Commit != ETextCommit::OnEnter && Commit != ETextCommit::OnUserMovedFocus) return;
                    SetPosePlaying(false);
                    if (FMath::IsNearlyEqual(GetJointAngles()[Axis], double(Value), .0001)) return;
                    SavePoseUndo();
                    SetJointAngle(Axis, Value);
                })
            ]
        ];
    }
    JointControls->AddSlot().AutoHeight()[ Angles ];
    JointControls->AddSlot().AutoHeight().Padding(0, 4, 0, 0)
    [
        SNew(SHorizontalBox)
        + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
        [ PoseButton(TEXT("全身旋转"), [this] { SelectWholeBodyRotation(); }) ]
        + SHorizontalBox::Slot().FillWidth(1.f)
        [
            SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(5, 4))
            .IsEnabled_Lambda([this] { return Pose.bRotateControls; })
            .OnClicked_Lambda([this] { ResetSelectedJoint(); return FReply::Handled(); })
            [ FitButtonLabel(SNew(STextBlock).Text(LocalText(TEXT("复位当前关节")))) ]
        ]
    ];
    JointControls->AddSlot().AutoHeight().Padding(0, 4)
    [
        SNew(SHorizontalBox)
        + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
        [ PoseButton(TEXT("撤销姿势"), [this] { UndoPose(); }) ]
        + SHorizontalBox::Slot().FillWidth(1.f)
        [ PoseButton(TEXT("姿势复位"), [this] { ResetPose(); }) ]
    ];

    const auto HasTimeline = [this] {
        return Pose.Clips.IsValidIndex(Pose.ClipIndex) && Pose.Clips[Pose.ClipIndex].DurationSeconds > 0.;
    };
    auto Motion = SNew(SVerticalBox)
        .Visibility_Lambda([this] { return Pose.Clips.IsValidIndex(Pose.ClipIndex) ? EVisibility::Visible : EVisibility::Collapsed; })
        + SVerticalBox::Slot().AutoHeight().Padding(0, 4)
        [
            SNew(SComboButton)
            .OnGetMenuContent_Lambda([this] {
                auto List = SNew(SVerticalBox);
                for (int32 Index = 0; Index < Pose.Clips.Num(); ++Index)
                    AddChoice(*List, FText::FromString(Pose.Clips[Index].Name), [this, Index] { SelectPoseClip(Index); });
                return Choices(List);
            })
            .ButtonContent()
            [
                SNew(STextBlock).Text_Lambda([this] {
                    return Pose.Clips.IsValidIndex(Pose.ClipIndex) ? FText::FromString(Pose.Clips[Pose.ClipIndex].Name) : FText();
                })
            ]
        ]
        + SVerticalBox::Slot().AutoHeight()
        [
            SNew(STextBlock).Text_Lambda([this] {
                if (!Pose.Clips.IsValidIndex(Pose.ClipIndex)) return FText();
                if (Pose.Clips[Pose.ClipIndex].DurationSeconds <= 0.) return LocalText(TEXT("单帧姿势"));
                return LocalText(FString::Printf(TEXT("%.3f / %.3f 秒"),
                    Pose.bPlaying ? Pose.DisplayedTime : Pose.Time, Pose.Clips[Pose.ClipIndex].DurationSeconds));
            })
        ]
        + SVerticalBox::Slot().AutoHeight()
        [
            SNew(SSlider).Visibility_Lambda([HasTimeline] { return HasTimeline() ? EVisibility::Visible : EVisibility::Collapsed; })
            .Value_Lambda([this] {
                const double Duration = Pose.Clips.IsValidIndex(Pose.ClipIndex) ? Pose.Clips[Pose.ClipIndex].DurationSeconds : 0.;
                return Duration > 0. ? float((Pose.bPlaying ? Pose.DisplayedTime : Pose.Time) / Duration) : 0.f;
            })
            .OnMouseCaptureBegin_Lambda([this] { SetPosePlaying(false); Pose.bScrubbing = true; })
            .OnMouseCaptureEnd_Lambda([this] { Pose.bScrubbing = false; SettlePose(); })
            .OnValueChanged_Lambda([this](float Value) {
                if (!Pose.Clips.IsValidIndex(Pose.ClipIndex)) return;
                SetPosePlaying(false);
                SamplePoseClip(Value * Pose.Clips[Pose.ClipIndex].DurationSeconds);
            })
        ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 3)
        [
            SNew(SHorizontalBox).Visibility_Lambda([HasTimeline] { return HasTimeline() ? EVisibility::Visible : EVisibility::Collapsed; })
            + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
            [ PoseButton(TEXT("上一帧"), [this] { StepPoseClip(-1); }) ]
            + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
            [
                SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(7, 5))
                .OnClicked_Lambda([this] { SetPosePlaying(!Pose.bPlaying); return FReply::Handled(); })
                [ FitButtonLabel(SNew(STextBlock).Text_Lambda([this] { return LocalText(Pose.bPlaying ? TEXT("暂停") : TEXT("播放")); })) ]
            ]
            + SHorizontalBox::Slot().FillWidth(1.f)[ PoseButton(TEXT("下一帧"), [this] { StepPoseClip(1); }) ]
        ];

    auto Mapping = SNew(SVerticalBox)
        .Visibility_Lambda([this] { return Pose.bMapping ? EVisibility::Visible : EVisibility::Collapsed; })
        .IsEnabled_Lambda([this] { return !Pose.bImporting; })
        + SVerticalBox::Slot().AutoHeight().Padding(0, 4)
        [ SNew(STextBlock).Text(LocalText(TEXT("匹配 FBX 骨链"))) ];
    for (uint8 Index = 0; Index < uint8(EAnatomyHumanoidJoint::Count); ++Index)
    {
        const auto Joint = EAnatomyHumanoidJoint(Index);
        if (Joint == EAnatomyHumanoidJoint::MidSpine) continue;
        const int32 Bone = Pose.Rig ? Pose.Rig->Find(AnatomyHumanoidJointName(Joint)) : INDEX_NONE;
        if (Bone == INDEX_NONE) continue;
        Mapping->AddSlot().AutoHeight().Padding(0, 2)
        [
            SNew(SHorizontalBox)
            + SHorizontalBox::Slot().FillWidth(.34f).VAlign(VAlign_Center)
            [ SNew(STextBlock).Text(Pose.Rig->Bones[Bone].Label()) ]
            + SHorizontalBox::Slot().FillWidth(.66f)
            [
                SNew(SComboButton)
                .OnGetMenuContent_Lambda([this, Joint] {
                    auto List = SNew(SVerticalBox);
                    AddChoice(*List, LocalText(TEXT("自动匹配")), [this, Joint] { Pose.SourceOverrides.Remove(Joint); });
                    AddChoice(*List, LocalText(TEXT("不绑定")), [this, Joint] { Pose.SourceOverrides.Add(Joint, FString()); });
                    for (const auto& Path : Pose.SourceNodes)
                        AddChoice(*List, LocalText(Path), [this, Joint, Path] { Pose.SourceOverrides.Add(Joint, Path); });
                    return Choices(List);
                })
                .ButtonContent()
                [
                    SNew(STextBlock).Text_Lambda([this, Joint] {
                        const FString* Name = Pose.SourceOverrides.Find(Joint);
                        if (!Name) Name = Pose.DetectedBones.Find(Joint);
                        if (!Name) return LocalText(TEXT("选择源骨骼"));
                        return (Name->IsEmpty() ? LocalText(TEXT("不绑定")) : FText::FromString(Name->Right(44)));
                    })
                ]
            ]
        ];
    }
    Mapping->AddSlot().AutoHeight().Padding(0, 4)
    [ PoseButton(TEXT("应用匹配"), [this] { ImportPoseFile(Pose.MotionFile); }) ];

    return SNew(SVerticalBox)
        + SVerticalBox::Slot().AutoHeight()
        [
            SNew(SHorizontalBox).IsEnabled_Lambda([this] { return Pose.Rig.IsValid(); })
            + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
            [
                SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(7, 5))
                .OnClicked_Lambda([this] { TogglePoseMode(); return FReply::Handled(); })
                [
                    FitButtonLabel(SNew(STextBlock).Text_Lambda([this] {
                        return LocalText(Pose.bMode ? TEXT("退出摆姿势") : TEXT("摆姿势"));
                    }))
                ]
            ]
            + SHorizontalBox::Slot().FillWidth(1.f)[ PoseButton(TEXT("导入姿势／动画"), [this] { BeginPoseImport(); }) ]
        ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 5, 0, 2)
        [
            SNew(SHorizontalBox).IsEnabled_Lambda([this] { return Pose.Rig.IsValid(); })
            + SHorizontalBox::Slot().FillWidth(1.f).Padding(0, 0, 4, 0)
            [ PoseButton(TEXT("解剖"), [this] { SetPuppetMode(false); }) ]
            + SHorizontalBox::Slot().FillWidth(1.f)
            [ PoseButton(TEXT("人偶兼容"), [this] { SetPuppetMode(true); }) ]
        ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 2)
        [
            SNew(STextBlock)
            .Text_Lambda([this] { return LocalText(bPuppetMode ? TEXT("当前显示：人偶兼容") : TEXT("当前显示：解剖")); })
        ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 2)
        [
            SNew(SComboButton)
            .IsEnabled_Lambda([this] { return Pose.Rig.IsValid() && !Pose.bImporting; })
            .ToolTipText(LocalText(TEXT("选择下一次导入 PEP 时如何应用姿势。")))
            .OnGetMenuContent_Lambda([this] {
                auto List = SNew(SVerticalBox);
                AddChoice(*List, LocalText(TEXT("自动")), [this] { Pose.PepApplication = EAnatomyPepApplication::Automatic; });
                AddChoice(*List, LocalText(TEXT("从站姿应用")), [this] { Pose.PepApplication = EAnatomyPepApplication::Standing; });
                AddChoice(*List, LocalText(TEXT("叠加到当前姿势")), [this] { Pose.PepApplication = EAnatomyPepApplication::Overlay; });
                return List;
            })
            .ButtonContent()
            [
                SNew(STextBlock).Text_Lambda([this] {
                    switch (Pose.PepApplication)
                    {
                    case EAnatomyPepApplication::Standing: return LocalText(TEXT("PEP · 从站姿应用"));
                    case EAnatomyPepApplication::Overlay: return LocalText(TEXT("PEP · 叠加到当前姿势"));
                    default: return LocalText(TEXT("PEP · 自动"));
                    }
                })
            ]
        ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 5, 0, 2)
        [
            SNew(SCheckBox)
            .IsEnabled_Lambda([this] { return Pose.Rig.IsValid() && !bPuppetMode; })
            .IsChecked_Lambda([this] { return Pose.bSoftTissuePressure ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })
            .OnCheckStateChanged_Lambda([this](ECheckBoxState State) { SetSoftTissuePressure(State == ECheckBoxState::Checked); })
            .ToolTipText(LocalText(TEXT("控制接触挤压和关节弯曲产生的隆起。关闭后仍保留骨骼防穿出。")))
            [ SNew(STextBlock).Text(LocalText(TEXT("软组织挤压"))) ]
        ]
        + SVerticalBox::Slot().AutoHeight()[ JointControls ]
        + SVerticalBox::Slot().AutoHeight()[ Motion ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 3)
        [
            SNew(SButton).HAlign(HAlign_Fill).ContentPadding(FMargin(7, 5))
            .Visibility_Lambda([this] { return Pose.SourceNodes.IsEmpty() ? EVisibility::Collapsed : EVisibility::Visible; })
            .IsEnabled_Lambda([this] { return !Pose.bImporting; })
            .OnClicked_Lambda([this] { Pose.bMapping = !Pose.bMapping; return FReply::Handled(); })
            [
                FitButtonLabel(SNew(STextBlock).Text_Lambda([this] {
                    return LocalText(Pose.bMapping ? TEXT("收起骨骼映射") : TEXT("骨骼映射"));
                }))
            ]
        ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 3)
        [
            SNew(STextBlock).AutoWrapText(true)
            .Visibility_Lambda([this] { return Pose.Message.IsEmpty() ? EVisibility::Collapsed : EVisibility::Visible; })
            .Text_Lambda([this] { return LocalText(Pose.Message); })
        ]
        + SVerticalBox::Slot().AutoHeight()[ Mapping ]
        + SVerticalBox::Slot().AutoHeight().Padding(0, 6)[ SNew(SSeparator) ];
}
