#include "AnatomyRuntime.h"
#include "AnatomyPoseCoverageQa.h"
#include "AnatomyHipFold.h"

#include "Async/Async.h"
#include "Components/SceneComponent.h"
#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/BufferArchive.h"
#include "Serialization/JsonWriter.h"

namespace
{
void DumpSettledSkinMesh(const TCHAR* CaseName, const FAnatomyRig& Rig, const FAnatomyPoseFrame& Frame)
{
    static const FString Directory = [] {
        FString Result;
        FParse::Value(FCommandLine::Get(), TEXT("AnatomyAuditMeshDir="), Result);
        return Result;
    }();
    if (Directory.IsEmpty() || FPaths::IsRelative(Directory) || !Frame.Parts.IsValidIndex(Rig.SkinPart)) return;
    const auto& Points = Frame.Parts[Rig.SkinPart].Surface.Positions;
    FBufferArchive Raw;
    int32 Count = Points.Num();
    Raw << Count;
    for (const auto& Point : Points)
    {
        float X = Point.X, Y = -Point.Y, Z = Point.Z;
        Raw << X << Y << Z;
    }
    FFileHelper::SaveArrayToFile(Raw, *(Directory / (FString(CaseName) + TEXT(".bin"))));
}

enum class EPhase { Start, Case, Contact, Import, Playback, Pause, Cut, Split, Step, Pep, Done };

struct FCase
{
    const TCHAR* Name;
    const TCHAR* Joint;
    const TCHAR* Scene = TEXT("gallery");
    bool bRoomContact = false;
};
constexpr FCase Cases[]{
    {TEXT("head_turn"), TEXT("head")},
    {TEXT("arm_lift_elbow"), TEXT("forearm_l")},
    {TEXT("axial_trunk_twist"), TEXT("spine_02")},
    {TEXT("hand_cross_body"), TEXT("upperarm_l")},
    {TEXT("deep_knee"), TEXT("calf_l")},
    {TEXT("seated_contact"), TEXT("thigh_l"), TEXT("studio"), true},
    {TEXT("lying_contact"), TEXT("head"), TEXT("hospital"), true},
    {TEXT("head_lower"), TEXT("head")},
    {TEXT("side_lying_contact"), TEXT("upperarm_l"), TEXT("hospital"), true},
    {TEXT("palm_bracing"), TEXT("upperarm_l"), TEXT("studio"), true},
};
constexpr int32 PlaybackFrames = 60;
constexpr double PhaseTimeLimit = 120.;

double RotationDegrees(const FQuat4f& A, const FQuat4f& B)
{
    return FMath::RadiansToDegrees(2. * FMath::Acos(FMath::Clamp(double(FMath::Abs(A | B)), 0., 1.)));
}

TSharedPtr<FJsonObject> Statistics(TArray<double> Samples)
{
    auto Result = MakeShared<FJsonObject>();
    Result->SetNumberField(TEXT("count"), Samples.Num());
    if (Samples.IsEmpty()) return Result;
    Samples.Sort();
    double Sum = 0.;
    for (const double Value : Samples) Sum += Value;
    Result->SetNumberField(TEXT("mean"), Sum / Samples.Num());
    Result->SetNumberField(TEXT("min"), Samples[0]);
    Result->SetNumberField(TEXT("p01"), Samples[FMath::FloorToInt(.01 * (Samples.Num() - 1))]);
    Result->SetNumberField(TEXT("p50"), Samples[(Samples.Num() - 1) / 2]);
    Result->SetNumberField(TEXT("p95"), Samples[FMath::CeilToInt(.95 * (Samples.Num() - 1))]);
    Result->SetNumberField(TEXT("max"), Samples.Last());
    Result->SetNumberField(TEXT("p99"), Samples[FMath::CeilToInt(.99 * (Samples.Num() - 1))]);
    return Result;
}

void RotateBone(const FAnatomyRig& Rig, FAnatomyPose& Pose, const TCHAR* Id, FVector3f Axis, float Degrees)
{
    const int32 Index = Rig.Find(Id);
    if (Index != INDEX_NONE)
    {
        const FQuat4f Rotation(Axis, FMath::DegreesToRadians(Degrees));
        Pose.Rotations[Index] = ClampAnatomyJoint(Rig.Bones[Index], Rotation * Pose.Rotations[Index]);
    }
}

void FlexBone(const FAnatomyRig& Rig, FAnatomyPose& Pose, const TCHAR* Id, float Degrees)
{
    if (const int32 Index = Rig.Find(Id); Index != INDEX_NONE)
        RotateBone(Rig, Pose, Id, Rig.Bones[Index].Hinge, Degrees);
}

bool CheckPoseManipulation(const FAnatomyRig& Rig, FJsonObject& Report)
{
    bool bValid = true;
    auto Controls = MakeShared<FJsonObject>();
    for (const TCHAR* Id : {TEXT("forearm_l"), TEXT("forearm_r"), TEXT("calf_l"), TEXT("calf_r")})
    {
        const int32 Joint = Rig.Find(Id);
        const int32 End = AnatomyLimbPoleEndpoint(Rig, Joint);
        if (End == INDEX_NONE) return false;
        const int32 Upper = Rig.Bones[Joint].Parent;
        if (Upper == INDEX_NONE) return false;
        FAnatomyPose Pose;
        Pose.Rotations.Init(FQuat4f::Identity, Rig.Bones.Num());
        FlexBone(Rig, Pose, Id, 65.f);
        const auto Before = AnatomyForwardKinematics(Rig, Pose);
        const auto Axis = (Before[End].Head - Before[Upper].Head).GetSafeNormal();
        const auto Target = Before[Upper].Head + FQuat4f(Axis, .34f).RotateVector(Before[Joint].Head - Before[Upper].Head);
        const bool bSolved = SetAnatomyLimbPole(Rig, Pose, Joint, End, Target);
        const auto After = AnatomyForwardKinematics(Rig, Pose);
        const double PivotMotion = FVector3f::Dist(After[Joint].Head, Before[Joint].Head) * 1000.;
        const double EndError = FVector3f::Dist(After[End].Head, Before[End].Head) * 1000.;
        const double EndAngle = RotationDegrees(After[End].Rotation, Before[End].Rotation);
        auto Limb = MakeShared<FJsonObject>();
        Limb->SetNumberField(TEXT("joint_motion_mm"), PivotMotion);
        Limb->SetNumberField(TEXT("fixed_endpoint_error_mm"), EndError);
        Limb->SetNumberField(TEXT("fixed_orientation_error_deg"), EndAngle);
        Controls->SetObjectField(Id, Limb);
        bValid &= bSolved && PivotMotion > 10. && EndError < .5 && EndAngle < .15;
    }

    const int32 Root = Rig.Find(TEXT("root"));
    const int32 Pelvis = Rig.Find(TEXT("pelvis"));
    const int32 Head = Rig.Find(TEXT("head"));
    if (Root == INDEX_NONE || Pelvis == INDEX_NONE || Head == INDEX_NONE) return false;
    FAnatomyPose Pose;
    Pose.Rotations.Init(FQuat4f::Identity, Rig.Bones.Num());
    Pose.Translation = FVector3f(.11f, -.02f, .06f);
    const auto Before = AnatomyForwardKinematics(Rig, Pose);
    SetAnatomyPoseRotation(Rig, Pose, Root, FQuat4f(FVector3f::YAxisVector, .45f));
    const auto After = AnatomyForwardKinematics(Rig, Pose);
    const double CenterError = FVector3f::Dist(Before[Pelvis].Head, After[Pelvis].Head) * 1000.;
    const double HeadAngle = RotationDegrees(Before[Head].Rotation, After[Head].Rotation);
    Controls->SetNumberField(TEXT("body_rotation_pelvis_drift_mm"), CenterError);
    Controls->SetNumberField(TEXT("body_rotation_head_angle_deg"), HeadAngle);
    Report.SetObjectField(TEXT("pose_controls"), Controls);
    return bValid && CenterError < .2 && HeadAngle > 20.;
}

bool MeasurePoseSweeps(const FAnatomyRig& Rig, const TArray<FCutPartData>& Rest,
    const FTransform& Body, const FAnatomyContactRoom* Room, FJsonObject& Report)
{
    const int32 Skin = Rig.SkinPart;
    TBitArray<> Preview(false, Rest.Num());
    Preview[Skin] = true;
    TArray<TSharedPtr<FJsonValue>> Results;
    struct FTrack { const TCHAR* Joint; float Begin, End, Oblique; };
    const FTrack Tracks[]{
        {TEXT("thigh_r"), 0, 120, 0}, {TEXT("thigh_l"), 0, 120, 0},
        {TEXT("thigh_r"), 0, 120, 20}, {TEXT("thigh_l"), 0, 120, -20},
        {TEXT("head"), -40, 48, 0}, {TEXT("head"), -40, 48, 24},
    };
    bool bPassed = true;
    for (const auto& Track : Tracks)
    {
        const int32 Joint = Rig.Find(Track.Joint);
        if (!Rig.Bones.IsValidIndex(Joint)) return false;
        const bool bLeg = Rig.Bones[Joint].Id.StartsWith(TEXT("thigh"));
        const int32 Steps = FMath::CeilToInt((Track.End - Track.Begin) / 4.f);
        TArray<TArray<FVector3f>> Outbound;
        TArray<FVector3f> Previous;
        TArray<double> StepDistances;
        double ReturnError = 0.;
        for (int32 Step = 0; Step <= 2 * Steps; ++Step)
        {
            const int32 Index = Steps - FMath::Abs(Step - Steps);
            const float Angle = FMath::Lerp(Track.Begin, Track.End, float(Index) / Steps);
            FAnatomyPose Input;
            Input.Rotations.Init(FQuat4f::Identity, Rig.Bones.Num());
            Input.bNeutral = false;
            RotateBone(Rig, Input, Track.Joint, FVector3f::XAxisVector, Angle);
            RotateBone(Rig, Input, Track.Joint, bLeg ? FVector3f::YAxisVector : FVector3f::ZAxisVector, Track.Oblique);
            if (bLeg) FlexBone(Rig, Input, Rig.Bones[Joint].Id.EndsWith(TEXT("_r")) ? TEXT("calf_r") : TEXT("calf_l"),
                FMath::Min(130.f, Angle * 1.4f));
            const auto Frame = EvaluateAnatomyPose(Rig, Rest, Input, Body, Room, -1, &Preview);
            const auto& Positions = Frame.Parts[Skin].Surface.Positions;
            TArray<FVector3f> Current;
            double Travel = 0.;
            for (int32 I = 0; I < Positions.Num(); I += 8)
            {
                const auto RestPoint = AnatomyToPosePoint(Rest[Skin].Exterior.mesh.vertices[I].position);
                if (bLeg ? RestPoint.Z < .68f || RestPoint.Z > 1.14f : RestPoint.Z < 1.46f) continue;
                if (Positions[I].ContainsNaN()) return false;
                const int32 Sample = Current.Add(Positions[I]);
                if (!Previous.IsEmpty()) Travel = FMath::Max(Travel, 1000. * FVector3f::Distance(Previous[Sample], Positions[I]));
                if (Step > Steps) ReturnError = FMath::Max(ReturnError,
                    1000. * FVector3f::Distance(Outbound[Index][Sample], Positions[I]));
            }
            if (Current.IsEmpty()) return false;
            if (Step > 0) StepDistances.Add(Travel);
            if (Step <= Steps) Outbound.Add(Current);
            Previous = MoveTemp(Current);
        }
        auto Row = MakeShared<FJsonObject>();
        Row->SetStringField(TEXT("joint"), Track.Joint);
        Row->SetNumberField(TEXT("oblique_deg"), Track.Oblique);
        Row->SetNumberField(TEXT("frames"), 2*Steps+1);
        Row->SetNumberField(TEXT("samples_per_frame"), Previous.Num());
        Row->SetNumberField(TEXT("return_error_mm"), ReturnError);
        Row->SetObjectField(TEXT("largest_sample_motion_per_step_mm"), Statistics(MoveTemp(StepDistances)));
        Results.Add(MakeShared<FJsonValueObject>(Row));
        bPassed &= ReturnError < .1;
    }
    Report.SetArrayField(TEXT("continuous_pose_sweeps"), Results);
    return bPassed;
}

bool MeasureArticulationCoverage(const FAnatomyData& Data, const FAnatomyRig& Rig,
    const TArray<FCutPartData>& Rest, const FTransform& BodyTransform, const FAnatomyContactRoom* Room,
    const FAnatomyPoseCoverageAudit& Audit, FJsonObject& Report)
{
    // Zero vector selects the joint's anatomical hinge in the loaded rig.
    using V = FVector3f;
    struct FJointAngle { const TCHAR* Joint; V Axis; float Angle; };
    struct FSample { const TCHAR* Name; std::initializer_list<FJointAngle> Angles; };
    const FSample Samples[]{
        {TEXT("hip_forward_oblique_right"), {{TEXT("thigh_r"), V::XAxisVector, 110}, {TEXT("thigh_r"), V::YAxisVector, 32},
            {TEXT("thigh_r"), V::ZAxisVector, -25}, {TEXT("calf_r"), V::ZeroVector, 128}}},
        {TEXT("hip_forward_oblique_left"), {{TEXT("thigh_l"), V::XAxisVector, 110}, {TEXT("thigh_l"), V::YAxisVector, -32},
            {TEXT("thigh_l"), V::ZAxisVector, 25}, {TEXT("calf_l"), V::ZeroVector, 128}}},
        {TEXT("trunk_deep_arch"), {{TEXT("spine"), V::XAxisVector, 25}, {TEXT("spine_02"), V::XAxisVector, 25},
            {TEXT("chest"), V::XAxisVector, 20}, {TEXT("neck"), V::XAxisVector, 22}}},
        {TEXT("trunk_side_bend"), {{TEXT("spine"), V::YAxisVector, 27}, {TEXT("spine_02"), V::YAxisVector, 26},
            {TEXT("chest"), V::ZAxisVector, 25}}},
        {TEXT("deep_squat_and_arms"), {{TEXT("thigh_l"), V::XAxisVector, 108}, {TEXT("thigh_r"), V::XAxisVector, 108},
            {TEXT("calf_l"), V::ZeroVector, 138}, {TEXT("calf_r"), V::ZeroVector, 138}, {TEXT("foot_l"), V::XAxisVector, -31},
            {TEXT("foot_r"), V::XAxisVector, -31}, {TEXT("spine"), V::XAxisVector, -22}, {TEXT("upperarm_l"), V::ZAxisVector, 72},
            {TEXT("upperarm_r"), V::ZAxisVector, -72}, {TEXT("forearm_l"), V::ZeroVector, 112}, {TEXT("forearm_r"), V::ZeroVector, 112}}},
        {TEXT("shoulder_elbow_wrist_combined"), {{TEXT("clavicle_l"), V::YAxisVector, -20}, {TEXT("upperarm_l"), V::YAxisVector, -78},
            {TEXT("forearm_l"), V::ZeroVector, 128}, {TEXT("forearm_l"), V::XAxisVector, 46}, {TEXT("hand_l"), V::YAxisVector, 54},
            {TEXT("index_02_l"), V::ZeroVector, 70}, {TEXT("thumb_02_l"), V::ZeroVector, 53}}},
        {TEXT("single_leg_20"), {{TEXT("thigh_r"), V::XAxisVector, 20}, {TEXT("calf_r"), V::ZeroVector, 44}}},
        {TEXT("single_leg_55"), {{TEXT("thigh_r"), V::XAxisVector, 55}, {TEXT("calf_r"), V::ZeroVector, 94}}},
        {TEXT("single_leg_84"), {{TEXT("thigh_r"), V::XAxisVector, 84}, {TEXT("calf_r"), V::ZeroVector, 122}}},
        {TEXT("single_leg_105"), {{TEXT("thigh_r"), V::XAxisVector, 105}, {TEXT("calf_r"), V::ZeroVector, 130}}},
        {TEXT("single_leg_120"), {{TEXT("thigh_r"), V::XAxisVector, 120}, {TEXT("calf_r"), V::ZeroVector, 130}}},
        {TEXT("left_leg_105"), {{TEXT("thigh_l"), V::XAxisVector, 105}, {TEXT("calf_l"), V::ZeroVector, 130}}},
        {TEXT("left_leg_84"), {{TEXT("thigh_l"), V::XAxisVector, 84}, {TEXT("calf_l"), V::ZeroVector, 122}}},
        {TEXT("left_leg_120"), {{TEXT("thigh_l"), V::XAxisVector, 120}, {TEXT("calf_l"), V::ZeroVector, 130}}},
        {TEXT("both_legs_105"), {{TEXT("thigh_r"), V::XAxisVector, 105}, {TEXT("thigh_l"), V::XAxisVector, 105},
            {TEXT("calf_r"), V::ZeroVector, 130}, {TEXT("calf_l"), V::ZeroVector, 130}}},
        {TEXT("hip_moderate_flex"), {{TEXT("thigh_l"), V::XAxisVector, 50}, {TEXT("thigh_r"), V::XAxisVector, 50}}},
        {TEXT("hip_deep_flex_twist"), {{TEXT("thigh_l"), V::XAxisVector, 100}, {TEXT("thigh_l"), V::ZAxisVector, 28},
            {TEXT("calf_l"), V::ZeroVector, 100}}},
        {TEXT("hip_abduction_with_twist"), {{TEXT("thigh_l"), V::YAxisVector, -55}, {TEXT("thigh_r"), V::YAxisVector, 55},
            {TEXT("thigh_l"), V::ZAxisVector, 38}, {TEXT("thigh_r"), V::ZAxisVector, -38}}},
        {TEXT("knee_50"), {{TEXT("calf_l"), V::ZeroVector, 50}, {TEXT("calf_r"), V::ZeroVector, 50}}},
        {TEXT("knee_90"), {{TEXT("calf_l"), V::ZeroVector, 90}, {TEXT("calf_r"), V::ZeroVector, 90}}},
        {TEXT("knee_135"), {{TEXT("thigh_l"), V::XAxisVector, 72}, {TEXT("thigh_r"), V::XAxisVector, 72},
            {TEXT("calf_l"), V::ZeroVector, 135}, {TEXT("calf_r"), V::ZeroVector, 135}}},
        {TEXT("ankle_opposite_flexion"), {{TEXT("foot_l"), V::XAxisVector, 30}, {TEXT("foot_r"), V::XAxisVector, -48}}},
        {TEXT("ankle_flex_with_roll"), {{TEXT("foot_l"), V::XAxisVector, -43}, {TEXT("foot_l"), V::YAxisVector, -22},
            {TEXT("foot_r"), V::XAxisVector, 24}, {TEXT("foot_r"), V::ZAxisVector, 30},
            {TEXT("toe_l"), V::XAxisVector, 32}, {TEXT("toe_r"), V::XAxisVector, -40}}},
        {TEXT("neck_turn_with_side_tilt"), {{TEXT("neck"), V::ZAxisVector, 36}, {TEXT("head"), V::ZAxisVector, 27},
            {TEXT("neck"), V::YAxisVector, 25}}},
        {TEXT("neck_look_up"), {{TEXT("neck"), V::XAxisVector, 18}, {TEXT("head"), V::XAxisVector, 36}}},
        {TEXT("head_only_extension_38_8"), {{TEXT("head"), V::XAxisVector, 38.8f}}},
        {TEXT("head_only_flexion"), {{TEXT("head"), V::XAxisVector, -32}}},
        {TEXT("jaw_open"), {{TEXT("jaw"), V::ZeroVector, 24}}},
        {TEXT("head_extension_turn_jaw"), {{TEXT("head"), V::XAxisVector, 29}, {TEXT("head"), V::ZAxisVector, 24},
            {TEXT("jaw"), V::ZeroVector, 18}}},
        {TEXT("bilateral_finger_grip"), {{TEXT("middle_02_l"), V::ZeroVector, 55}, {TEXT("middle_02_r"), V::ZeroVector, 55},
            {TEXT("ring_02_l"), V::ZeroVector, 55}, {TEXT("ring_02_r"), V::ZeroVector, 55}}},
        {TEXT("shoulders_overhead"), {{TEXT("clavicle_l"), V::YAxisVector, -19}, {TEXT("clavicle_r"), V::YAxisVector, 19},
            {TEXT("upperarm_l"), V::YAxisVector, -83}, {TEXT("upperarm_r"), V::YAxisVector, 83}}},
        {TEXT("shoulders_forward_cross"), {{TEXT("upperarm_l"), V::ZAxisVector, 70}, {TEXT("upperarm_r"), V::ZAxisVector, -65},
            {TEXT("forearm_l"), V::ZeroVector, 90}, {TEXT("forearm_r"), V::ZeroVector, 65}}},
        {TEXT("elbow_deep_flex_roll"), {{TEXT("forearm_l"), V::ZeroVector, 134}, {TEXT("forearm_l"), V::XAxisVector, 55},
            {TEXT("forearm_r"), V::ZeroVector, 118}, {TEXT("forearm_r"), V::XAxisVector, -50}}},
        {TEXT("wrist_and_index_curl"), {{TEXT("hand_l"), V::YAxisVector, 55}, {TEXT("hand_r"), V::YAxisVector, 50},
            {TEXT("index_02_l"), V::ZeroVector, 65}, {TEXT("index_03_l"), V::ZeroVector, 55},
            {TEXT("index_02_r"), V::ZeroVector, 65}, {TEXT("index_03_r"), V::ZeroVector, 55}}},
        {TEXT("wrist_side_bend_and_grip"), {{TEXT("hand_l"), V::ZAxisVector, -28}, {TEXT("hand_r"), V::ZAxisVector, 28},
            {TEXT("thumb_02_l"), V::ZeroVector, 46}, {TEXT("thumb_02_r"), V::ZeroVector, 46},
            {TEXT("pinky_03_l"), V::ZeroVector, 66}, {TEXT("pinky_03_r"), V::ZeroVector, 66}}},
        {TEXT("trunk_flex_and_twist"), {{TEXT("spine"), V::XAxisVector, -27}, {TEXT("spine_02"), V::ZAxisVector, 24},
            {TEXT("chest"), V::YAxisVector, 21}}},
    };
    const double Start = FPlatformTime::Seconds();
    bool bComplete = true;
    auto Result = MakeShared<FJsonObject>();
    TArray<TSharedPtr<FJsonValue>> Rows;
    for (const auto& Sample : Samples)
    {
        FAnatomyPose Input;
        Input.Rotations.Init(FQuat4f::Identity, Rig.Bones.Num());
        Input.bNeutral = false;
        bool bPresent = true;
        for (const auto& Angle : Sample.Angles)
        {
            const int32 Joint = Rig.Find(Angle.Joint);
            bPresent &= Joint != INDEX_NONE;
            if (Joint == INDEX_NONE) continue;
            const V Axis = Angle.Axis.IsNearlyZero() ? Rig.Bones[Joint].Hinge : Angle.Axis;
            bPresent &= !Axis.IsNearlyZero();
            if (!Axis.IsNearlyZero()) RotateBone(Rig, Input, Angle.Joint, Axis, Angle.Angle);
        }
        const auto Frame = EvaluateAnatomyPose(Rig, Rest, Input, BodyTransform, Room, -1);
        DumpSettledSkinMesh(Sample.Name, Rig, Frame);
        auto Row = Audit.Measure(Data, Rest, Frame);
        // Inspect the settled outer surface, after skin support and contact. The
        // middle of each dominant segment should retain its radial profile as it moves.
        const auto& Skin = Rest[Rig.SkinPart].Exterior.mesh;
        const auto& Positions = Frame.Parts[Rig.SkinPart].Surface.Positions;
        const auto& Weights = Rig.Parts[Rig.SkinPart].Surface;
        TArray<double> RadialError, FrontNeckEdges, RearNeckEdges, AbdominalRetreat, LeftAbdominalRetreat;
        const int32 Pelvis = Rig.Find(TEXT("pelvis"));
        const int32 Femurs[]{Rig.Find(TEXT("thigh_r")), Rig.Find(TEXT("thigh_l"))};
        FAnatomyThighPatch ThighPatches[2];
        TArray<double> FreeRetreat[2], AnteriorRadiusGain[2];
        for (const auto& Tri : Skin.triangles)
        {
            const auto& T = Tri.indices;
            const auto Center = (AnatomyToPosePoint(Skin.vertices[T[0]].position) +
                AnatomyToPosePoint(Skin.vertices[T[1]].position) + AnatomyToPosePoint(Skin.vertices[T[2]].position)) / 3.f;
            const int32 D = Center.X < 0.f ? 0 : 1;
            if (Femurs[D] == INDEX_NONE) continue;
            if (FAnatomyThighPatch::ContainsRestFace(Center, Rig.Bones[Femurs[D]].Head, D == 0 ? -1.f : 1.f))
                ThighPatches[D].Add(FIntVector(T[0], T[1], T[2]), Positions);
        }
        for (int32 I = 0; I < Positions.Num(); ++I)
        {
            const auto Source = AnatomyToPosePoint(Skin.vertices[I].position);
            const int32 D = Source.X < 0.f ? 0 : 1;
            if (Femurs[D] != INDEX_NONE && FMath::Abs(Source.X) > .055f && FMath::Abs(Source.X) < .145f)
            {
                const auto& Bone = Rig.Bones[Femurs[D]];
                const auto& Moved = Frame.Bones[Femurs[D]];
                const auto Axis = (Bone.Tail - Bone.Head).GetSafeNormal();
                const auto Offset = Source - Bone.Head;
                const float Along = Offset.Dot(Axis);
                const auto Radial = Offset - Along * Axis;
                if (Along > .075f && Along < .22f && Radial.Y > .065f)
                    AnteriorRadiusGain[D].Add(1000. * (Moved.Rotation.UnrotateVector(Positions[I] - Moved.Head) - Offset).Dot(Radial.GetSafeNormal()));
            }
            if (Pelvis != INDEX_NONE && FMath::Abs(Source.X) > .050f && FMath::Abs(Source.X) < .13f &&
                Source.Z > .99f && Source.Z < 1.07f && Source.Y > .04f)
            {
                const auto& Carrier = Frame.Bones[Pelvis];
                const auto InPelvis = Carrier.Rotation.UnrotateVector(Positions[I] - Carrier.Head) + Rig.Bones[Pelvis].Head;
                auto& SideRetreat = Source.X < 0.f ? AbdominalRetreat : LeftAbdominalRetreat;
                SideRetreat.Add(1000. * FMath::Max(0.f, Source.Y - InPelvis.Y));
                if (ThighPatches[D].Clearance(Positions[I]) > .012f) FreeRetreat[D].Add(SideRetreat.Last());
            }
            const auto& W = Weights[I];
            const int32 Id = W.Bones[0];
            if (W.Weights[0] < .65f) continue;
            const auto& B = Rig.Bones[Id];
            const auto& Moved = Frame.Bones[Id];
            if (Moved.Head.Equals(B.Head, .0001f) && Moved.Rotation.Equals(FQuat4f::Identity, .0001f)) continue;
            const FVector3f Axis = B.Tail - B.Head;
            const FVector3f Offset = AnatomyToPosePoint(Skin.vertices[I].position) - B.Head;
            const float Along = FVector3f::DotProduct(Offset, Axis) / Axis.SizeSquared();
            if (Along < .25f || Along > .75f) continue;
            const FVector3f Local = Moved.Rotation.UnrotateVector(Positions[I] - Moved.Head);
            const auto Unit = Axis.GetSafeNormal();
            RadialError.Add(1000. * FMath::Abs(FVector3f::CrossProduct(Local, Unit).Size() -
                FVector3f::CrossProduct(Offset, Unit).Size()));
        }
        Row->SetObjectField(TEXT("moving_segment_midshaft_radius_change_mm"), Statistics(MoveTemp(RadialError)));
        Row->SetObjectField(TEXT("right_lower_abdominal_retreat_mm"), Statistics(MoveTemp(AbdominalRetreat)));
        Row->SetObjectField(TEXT("left_lower_abdominal_retreat_mm"), Statistics(MoveTemp(LeftAbdominalRetreat)));
        Row->SetObjectField(TEXT("right_abdominal_retreat_gap_over_12mm"), Statistics(MoveTemp(FreeRetreat[0])));
        Row->SetObjectField(TEXT("left_abdominal_retreat_gap_over_12mm"), Statistics(MoveTemp(FreeRetreat[1])));
        Row->SetObjectField(TEXT("right_anterior_thigh_radius_gain_mm"), Statistics(MoveTemp(AnteriorRadiusGain[0])));
        Row->SetObjectField(TEXT("left_anterior_thigh_radius_gain_mm"), Statistics(MoveTemp(AnteriorRadiusGain[1])));
        TSet<uint64> Seen;
        for (const auto& Tri : Skin.triangles)
            for (int32 K = 0; K < 3; ++K)
            {
                const uint32 A = Tri.indices[K], B = Tri.indices[(K + 1) % 3];
                const auto P = AnatomyToPosePoint(Skin.vertices[A].position), Q = AnatomyToPosePoint(Skin.vertices[B].position);
                const auto Mid = .5f * (P + Q);
                if (FMath::Abs(Mid.X) >= .13f || Mid.Z <= 1.44f || Mid.Z >= 1.68f ||
                    (Mid.Y <= .005f && Mid.Y >= -.048f)) continue;
                const float Length = (P - Q).Size();
                if (Length <= .001f || Length >= .03f) continue;
                const uint64 Key = (uint64(FMath::Min(A, B)) << 32) | FMath::Max(A, B);
                if (Seen.Contains(Key)) continue;
                Seen.Add(Key);
                (Mid.Y > .005f ? FrontNeckEdges : RearNeckEdges).Add((Positions[A] - Positions[B]).Size() / Length);
            }
        Row->SetObjectField(TEXT("front_neck_edge_ratio"), Statistics(MoveTemp(FrontNeckEdges)));
        Row->SetObjectField(TEXT("rear_neck_edge_ratio"), Statistics(MoveTemp(RearNeckEdges)));
        Row->SetStringField(TEXT("name"), Sample.Name);
        Row->SetBoolField(TEXT("all_joints_available"), bPresent);
        bComplete &= bPresent && Row->GetBoolField(TEXT("complete"));
        Rows.Add(MakeShared<FJsonValueObject>(MoveTemp(Row)));
    }
    Result->SetArrayField(TEXT("poses"), Rows);
    Result->SetNumberField(TEXT("elapsed_seconds"), FPlatformTime::Seconds() - Start);
    Result->SetBoolField(TEXT("complete"), bComplete);
    Report.SetObjectField(TEXT("articulation_coverage"), Result);
    if (FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseContinuousSweep")))
        bComplete &= MeasurePoseSweeps(Rig, Rest, BodyTransform, Room, Report);
    return bComplete;
}

TSharedPtr<FAnatomyContactRoom, ESPMode::ThreadSafe> FlatFixture(const FTransform& Body, FVector Center, FVector2D HalfSize)
{
    // A QA-only flat seat, expressed in the same world-space mesh format as the room assets.
    anatomy_cut::Mesh Mesh;
    for (const FVector& Offset : {FVector(-HalfSize.X, -HalfSize.Y, 0.), FVector(HalfSize.X, -HalfSize.Y, 0.),
        FVector(HalfSize.X, HalfSize.Y, 0.), FVector(-HalfSize.X, HalfSize.Y, 0.)})
    {
        const FVector World = Body.TransformPosition(Center + Offset) / 100.;
        Mesh.vertices.push_back({{World.X, -World.Y, World.Z}, {0., 0., 1.}, {}});
    }
    Mesh.triangles = {{{0, 2, 1}, 0}, {{0, 3, 2}, 0}};
    auto Room = MakeShared<FAnatomyContactRoom, ESPMode::ThreadSafe>();
    Room->Add(anatomy_cut::PrepareMesh(MoveTemp(Mesh)));
    return Room;
}

FAnatomyPose MakeCase(const FAnatomyRig& Rig, int32 Case, FVector3f& Goal, int32& GoalBone)
{
    FAnatomyPose Input;
    Input.Rotations.Init(FQuat4f::Identity, Rig.Bones.Num());
    Input.bNeutral = false;
    if (Case == 0)
    {
        RotateBone(Rig, Input, TEXT("neck"), FVector3f::ZAxisVector, 23.f);
        RotateBone(Rig, Input, TEXT("head"), FVector3f::ZAxisVector, 25.f);
    }
    else if (Case == 1)
    {
        RotateBone(Rig, Input, TEXT("upperarm_l"), -FVector3f::YAxisVector, 53.f);
        FlexBone(Rig, Input, TEXT("forearm_l"), 73.f);
    }
    else if (Case == 2)
    {
        RotateBone(Rig, Input, TEXT("spine"), FVector3f::ZAxisVector, 17.f);
        RotateBone(Rig, Input, TEXT("spine_02"), FVector3f::ZAxisVector, 19.f);
        RotateBone(Rig, Input, TEXT("chest"), FVector3f::ZAxisVector, 14.f);
    }
    else if (Case == 3)
    {
        Goal = FVector3f(-.13f, .14f, 1.25f);
        GoalBone = Rig.Find(TEXT("hand_l"));
        SetAnatomyLimbTarget(Rig, Input, GoalBone, Goal);
    }
    else if (Case == 4)
    {
        RotateBone(Rig, Input, TEXT("thigh_l"), FVector3f::XAxisVector, 50.f);
        FlexBone(Rig, Input, TEXT("calf_l"), 119.f);
    }
    else if (Case == 5)
    {
        Input.Translation.Z = -.43f;
        for (const TCHAR* Id : {TEXT("thigh_l"), TEXT("thigh_r")})
            RotateBone(Rig, Input, Id, FVector3f::XAxisVector, 82.f);
        for (const TCHAR* Id : {TEXT("calf_l"), TEXT("calf_r")})
            FlexBone(Rig, Input, Id, 82.f);
    }
    else if (Case == 6)
    {
        // In the hospital +Y is up after the actual supine transform.
        Input.Translation.Y = -.028f;
        RotateBone(Rig, Input, TEXT("head"), FVector3f::ZAxisVector, 8.f);
    }
    else if (Case == 7)
    {
        RotateBone(Rig, Input, TEXT("neck"), -FVector3f::XAxisVector, 15.f);
        RotateBone(Rig, Input, TEXT("head"), -FVector3f::XAxisVector, 32.f);
    }
    else if (Case == 8)
    {
        RotateBone(Rig, Input, TEXT("upperarm_l"), FVector3f::YAxisVector, 81.f);
        RotateBone(Rig, Input, TEXT("upperarm_r"), -FVector3f::YAxisVector, 81.f);
        FlexBone(Rig, Input, TEXT("forearm_l"), 26.f);
        FlexBone(Rig, Input, TEXT("forearm_r"), 26.f);
    }
    else
    {
        Goal = FVector3f(.36f, .25f, 1.10f);
        GoalBone = Rig.Find(TEXT("hand_l"));
        SetAnatomyLimbTarget(Rig, Input, GoalBone, Goal);
    }
    return Input;
}

struct FTissueSample
{
    int32 Count = 0, ContactCount = 0;
    double SumSquare = 0., Maximum = 0., ContactMaximum = 0., ContactSumSquare = 0.;
};

struct FContactProbe
{
    FString Name;
    FVector3f Center;
    float Radius;
    int32 Count = 0;
    double Maximum = 0.;
};

bool AppendGeometry(FJsonObject& Result, const FAnatomyRig& Rig, const TArray<FCutPartData>& Rest,
    const FAnatomyPoseFrame& Frame, const FAnatomyPoseFrame* Comparison, bool bSelfContact, TArray<FContactProbe>& Probes)
{
    constexpr const TCHAR* Names[]{TEXT("rigid"), TEXT("skin"), TEXT("muscle"), TEXT("organ"), TEXT("conduit"), TEXT("fat")};
    FTissueSample Samples[UE_ARRAY_COUNT(Names)];
    double LengthError = 0., SegmentError = 0., RigidEdgeError = 0.;
    int32 Invalid = 0, RigidEdgeChecks = 0;
    for (int32 Index = 0; Index < Rig.Bones.Num(); ++Index)
    {
        const auto& Ref = Rig.Bones[Index];
        const auto& Bone = Frame.Bones[Index];
        const FVector3f Axis = Ref.Tail - Ref.Head;
        LengthError = FMath::Max(LengthError, double(FMath::Abs(Axis.Size() - Bone.Rotation.RotateVector(Axis).Size()) * 1000.f));
        if (Ref.Parent != INDEX_NONE)
        {
            const float Expected = FVector3f::Dist(Ref.Head, Rig.Bones[Ref.Parent].Head);
            const float Actual = FVector3f::Dist(Bone.Head, Frame.Bones[Ref.Parent].Head);
            SegmentError = FMath::Max(SegmentError, double(FMath::Abs(Expected - Actual) * 1000.f));
        }
        Invalid += Bone.Head.ContainsNaN() || Bone.Rotation.ContainsNaN();
    }
    for (int32 Index = 0; Index < Rest.Num(); ++Index)
    {
        const auto& Mesh = Rest[Index].Exterior.mesh;
        const auto& Surface = Frame.Parts[Index].Surface;
        const auto TissueKind = Rig.Parts[Index].Tissue;
        auto& Sample = Samples[static_cast<int32>(TissueKind)];
        const int32 Count = Surface.Positions.Num();
        if (Count != static_cast<int32>(Mesh.vertices.size()) || Count != Surface.Normals.Num())
        {
            ++Invalid;
            continue;
        }
        const int32 Step = TissueKind == EAnatomyTissue::Skin && !Probes.IsEmpty() ? 1 : FMath::Max(1, Count / 384);
        if (TissueKind == EAnatomyTissue::Rigid)
        {
            const auto& Weights = Rig.Parts[Index].Surface;
            const size_t Stride = FMath::Max<size_t>(1, Mesh.triangles.size() / 60);
            for (size_t Triangle = 0; Triangle < Mesh.triangles.size(); Triangle += Stride)
            {
                const auto& Ids = Mesh.triangles[Triangle].indices;
                for (int32 Edge = 0; Edge < 3; ++Edge)
                {
                    const int32 A = static_cast<int32>(Ids[Edge]);
                    const int32 B = static_cast<int32>(Ids[(Edge + 1) % 3]);
                    if (Weights[A].Weights[0] < .9999f || Weights[B].Weights[0] < .9999f ||
                        Weights[A].Bones[0] != Weights[B].Bones[0]) continue;
                    const double Expected = FVector3f::Dist(AnatomyToPosePoint(Mesh.vertices[A].position),
                        AnatomyToPosePoint(Mesh.vertices[B].position));
                    const double Actual = FVector3f::Dist(Surface.Positions[A], Surface.Positions[B]);
                    RigidEdgeError = FMath::Max(RigidEdgeError, FMath::Abs(Expected - Actual) * 1000.);
                    ++RigidEdgeChecks;
                }
            }
        }
        for (int32 Point = 0; Point < Count; Point += Step)
        {
            const auto& Position = Surface.Positions[Point];
            if (Position.ContainsNaN() || Surface.Normals[Point].ContainsNaN())
            {
                ++Invalid;
                continue;
            }
            const double Delta = FVector3f::Dist(Position, AnatomyToPosePoint(Mesh.vertices[Point].position)) * 1000.;
            ++Sample.Count;
            Sample.SumSquare += FMath::Square(Delta);
            Sample.Maximum = FMath::Max(Sample.Maximum, Delta);
            if (Comparison)
            {
                const double Contact = FVector3f::Dist(Position, Comparison->Parts[Index].Surface.Positions[Point]) * 1000.;
                Sample.ContactMaximum = FMath::Max(Sample.ContactMaximum, Contact);
                Sample.ContactSumSquare += FMath::Square(Contact);
                Sample.ContactCount += Contact > .05;
                if (TissueKind == EAnatomyTissue::Skin)
                {
                    for (auto& Probe : Probes)
                    {
                        if (FVector3f::DistSquared(Position, Probe.Center) >= FMath::Square(Probe.Radius)) continue;
                        Probe.Count += Contact > .05;
                        Probe.Maximum = FMath::Max(Probe.Maximum, Contact);
                    }
                }
            }
        }
    }
    auto Tissue = MakeShared<FJsonObject>();
    for (int32 I = 0; I < UE_ARRAY_COUNT(Names); ++I)
    {
        const auto& Sample = Samples[I];
        const auto Record = MakeShared<FJsonObject>();
        Record->SetNumberField(TEXT("samples"), Sample.Count);
        const double Denominator = FMath::Max(1, Sample.Count);
        Record->SetNumberField(TEXT("motion_rms_mm"), FMath::Sqrt(Sample.SumSquare / Denominator));
        Record->SetNumberField(TEXT("motion_max_mm"), Sample.Maximum);
        if (Comparison)
        {
            Record->SetNumberField(bSelfContact ? TEXT("self_contact_samples") : TEXT("room_contact_samples"), Sample.ContactCount);
            Record->SetNumberField(bSelfContact ? TEXT("self_contact_rms_delta_mm") : TEXT("room_contact_rms_delta_mm"),
                FMath::Sqrt(Sample.ContactSumSquare / Denominator));
            Record->SetNumberField(bSelfContact ? TEXT("self_contact_max_delta_mm") : TEXT("room_contact_max_delta_mm"),
                Sample.ContactMaximum);
        }
        Tissue->SetObjectField(Names[I], Record);
    }
    Result.SetObjectField(TEXT("tissues"), Tissue);
    if (!Probes.IsEmpty())
    {
        auto Contacts = MakeShared<FJsonObject>();
        for (const auto& Probe : Probes)
        {
            auto Record = MakeShared<FJsonObject>();
            Record->SetNumberField(TEXT("skin_samples_over_0_05_mm"), Probe.Count);
            Record->SetNumberField(TEXT("skin_max_delta_mm"), Probe.Maximum);
            Contacts->SetObjectField(Probe.Name, Record);
        }
        Result.SetObjectField(TEXT("regional_contact"), Contacts);
    }
    Result.SetNumberField(TEXT("bone_length_max_error_mm"), LengthError);
    Result.SetNumberField(TEXT("child_link_length_max_error_mm"), SegmentError);
    Result.SetNumberField(TEXT("rigid_mesh_edge_max_error_mm"), RigidEdgeError);
    Result.SetNumberField(TEXT("rigid_mesh_edge_checks"), RigidEdgeChecks);
    Result.SetNumberField(TEXT("skin_motion_max_mm"), Samples[static_cast<int32>(EAnatomyTissue::Skin)].Maximum);
    Result.SetNumberField(TEXT("invalid_samples"), Invalid);
    return Invalid == 0 && LengthError < .02 && SegmentError < .02 && RigidEdgeChecks > 0 && RigidEdgeError < .1;
}
}

struct FAnatomyPoseQaState
{
    FString Output, Fixture, PepFile;
    FAnatomyPose BeforePep;
    EPhase Phase = EPhase::Start;
    int32 Case = 0, Cycles = 0;
    double Started = 0., PhaseStarted = 0., PreviousFrame = 0., PlaybackStart = 0.;
    int64 Seen = -1, CutRevision = -1, LatchedPreviewRevision = -1, PausedPoseRevision = -1;
    double PlaybackMaxRotation = 0., PlaybackSkinMove = 0., LatchedClipSeconds = 0.;
    double PlaybackRigidError = 0.;
    TArray<FQuat4f> PlaybackInitialRotations;
    TArray<FVector3f> PlaybackInitialSkin;
    int32 SkinPart = INDEX_NONE;
    bool bPassed = true;
    bool bCoverageOnly = false;
    bool bArticulationSweep = false;
    TSharedPtr<FJsonObject> Root = MakeShared<FJsonObject>();
    TSharedPtr<FJsonObject> Current, Cut;
    TArray<TSharedPtr<FJsonValue>> CaseRecords, CutRecords;
    TArray<double> Evaluation, Cadence, FrameTimes;
    TArray<FContactProbe> Probes;
    TFuture<FAnatomyPoseFrame> ContactReference;
    TUniquePtr<FAnatomyPoseCoverageAudit> Coverage;
    int32 GoalBone = INDEX_NONE;
    FVector3f Goal = FVector3f::ZeroVector;

    void Next(EPhase Target, double Now)
    {
        Phase = Target;
        PhaseStarted = Now;
    }

    void Finish(const FString& Error, double Now)
    {
        Root->SetBoolField(TEXT("passed"), Error.IsEmpty() && bPassed);
        if (!Error.IsEmpty()) Root->SetStringField(TEXT("error"), Error);
        Root->SetNumberField(TEXT("elapsed_seconds"), Now - Started);
        Root->SetArrayField(TEXT("cases"), CaseRecords);
        Root->SetArrayField(TEXT("paused_cuts"), CutRecords);
        FString Json;
        const auto Writer = TJsonWriterFactory<>::Create(&Json);
        const bool bSerialized = FJsonSerializer::Serialize(Root.ToSharedRef(), Writer);
        IFileManager::Get().MakeDirectory(*FPaths::GetPath(Output), true);
        const bool bSaved = bSerialized && FFileHelper::SaveStringToFile(Json, *Output, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
        const bool bSuccess = bSaved && Error.IsEmpty() && bPassed;
        UE_LOG(LogTemp, Display, TEXT("ANATOMY_POSE_QA %s output=%s detail=%s"),
            bSuccess ? TEXT("PASS") : TEXT("FAIL"), *Output, *Error);
        Next(EPhase::Done, Now);
    }
};

void FAnatomyViewerRuntime::RecordPoseQaCut(const FSectionWork& Work)
{
    if (!PoseQa || !Work.bPhysical || Work.Revision != PoseQa->CutRevision || !Pose.Displayed ||
        Work.PoseRevision != PoseQa->PausedPoseRevision || Work.PoseRevision != Pose.Displayed->Revision) return;
    int64 Caps = 0, Other = 0;
    int32 Open = 0;
    for (const auto& Piece : Work.Pieces)
    {
        Caps += Piece.Mesh.cap.triangles.size();
        Other += Piece.Positive.cap.triangles.size();
        Open += Piece.Mesh.open_components > 0 || Piece.Positive.open_components > 0 ||
            Piece.Mesh.invalid_domains > 0 || Piece.Positive.invalid_domains > 0;
    }
    auto Record = MakeShared<FJsonObject>();
    Record->SetBoolField(TEXT("split"), Work.bSplit);
    Record->SetNumberField(TEXT("wall_seconds"), FPlatformTime::Seconds() - PoseQa->PhaseStarted);
    Record->SetNumberField(TEXT("cut_ms"), Work.CutMs);
    Record->SetNumberField(TEXT("pose_revision"), Work.PoseRevision);
    Record->SetNumberField(TEXT("near_cap_triangles"), Caps);
    Record->SetNumberField(TEXT("far_cap_triangles"), Other);
    Record->SetNumberField(TEXT("approx_backing_triangles"), Work.Gap.triangles.size() + Work.PositiveGap.triangles.size());
    Record->SetNumberField(TEXT("parts_with_open_contours"), Open);
    PoseQa->bPassed &= Caps > 0 && (!Work.bSplit || Other > 0) && FMath::IsFinite(Work.CutMs);
    PoseQa->Cut = MoveTemp(Record);
}

void FAnatomyViewerRuntime::TickPoseQa()
{
    static const bool bRequested = FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseQA")) ||
        FCString::Strifind(FCommandLine::Get(), TEXT("-AnatomyPoseQA=")) != nullptr;
    if (!bRequested) return;
    const double Now = FPlatformTime::Seconds();
    if (!PoseQa)
    {
        PoseQa = MakeShared<FAnatomyPoseQaState>();
        auto& Qa = *PoseQa;
        Qa.Started = Qa.PhaseStarted = Now;
        FParse::Value(FCommandLine::Get(), TEXT("AnatomyPoseQA="), Qa.Output);
        FParse::Value(FCommandLine::Get(), TEXT("AnatomyPoseFbx="), Qa.Fixture);
        FParse::Value(FCommandLine::Get(), TEXT("AnatomyPosePep="), Qa.PepFile);
        if (Qa.Output.IsEmpty() || FPaths::IsRelative(Qa.Output))
        {
            UE_LOG(LogTemp, Error, TEXT("ANATOMY_POSE_QA requires an absolute JSON output path."));
            Qa.Next(EPhase::Done, Now);
            return;
        }
        if (!Pose.Rig || !BodyRoot || !CutData)
        {
            Qa.Finish(Pose.Message.IsEmpty() ? TEXT("Runtime rig or body unavailable") : Pose.Message, Now);
            return;
        }
        for (int32 Index = 0; Index < Pose.Rig->Bones.Num(); ++Index)
        {
            const FString& Name = Pose.Rig->Bones[Index].Id;
            if (Pose.Rig->Find(Name) == Index) continue;
            Qa.Finish(FString(TEXT("Rig bone lookup failed: ")) + Name, Now);
            return;
        }
        Qa.SkinPart = Data.Parts.IndexOfByPredicate([](const FAnatomyPart& Part) { return Part.Kind == TEXT("skin"); });
        if (Qa.SkinPart == INDEX_NONE)
        {
            Qa.Finish(TEXT("QA skin part unavailable"), Now);
            return;
        }
        Qa.bCoverageOnly = FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseCoverageOnly"));
        Qa.bArticulationSweep = FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseCoverageSweep"));
        if (Qa.bCoverageOnly || Qa.bArticulationSweep || FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseCoverage")))
        {
            Qa.Coverage = MakeUnique<FAnatomyPoseCoverageAudit>();
            if (!Qa.Coverage->Initialize(Data, *CutData, Qa.SkinPart))
            {
                Qa.Finish(TEXT("Full body coverage audit could not initialize"), Now);
                return;
            }
            Qa.Root->SetStringField(TEXT("coverage_scope"),
                TEXT("Uncut exterior envelope, sampled internal vertices and face centers. Excludes eyes, teeth, hair, and the displaced reference cerebrum."));
            Qa.Root->SetBoolField(TEXT("coverage_only"), Qa.bCoverageOnly);
        }
        Qa.Root->SetNumberField(TEXT("rig_bones"), Pose.Rig->Bones.Num());
        Qa.bPassed &= CheckPoseManipulation(*Pose.Rig, *Qa.Root);
        Qa.Root->SetNumberField(TEXT("rig_parts"), Pose.Rig->Parts.Num());
        Qa.Root->SetNumberField(TEXT("quality"), Quality);
        if (bAutoQuality) SetQuality(Quality, false, false);
        SetSectionMode(EAnatomySectionMode::Off);
    }
    auto& Qa = *PoseQa;
    if (Qa.Phase == EPhase::Done) return;
    if (Now - Qa.PhaseStarted > PhaseTimeLimit)
    {
        Qa.Root->SetNumberField(TEXT("timed_out_stage"), static_cast<int32>(Qa.Phase));
        Qa.Root->SetNumberField(TEXT("playback_frames_observed"), Qa.Evaluation.Num());
        Qa.Finish(TEXT("QA stage timed out"), Now);
        return;
    }
    const auto SceneFor = [this](const TCHAR* Id) {
        return Data.Scenes.IndexOfByPredicate([Id](const FAnatomyScene& Scene) { return Scene.Id == Id; });
    };
    const auto Settled = [this] {
        return Pose.Displayed && !Pose.Displayed->bPreview && Pose.Presented == Pose.Requested && !Pose.bEvaluating;
    };
    const auto FinishCase = [&](const FAnatomyPoseFrame* Comparison) {
        const bool bSelfContact = Qa.Case == 4;
        const bool bValid = AppendGeometry(*Qa.Current, *Pose.Rig, *CutData, *Pose.Displayed, Comparison, bSelfContact, Qa.Probes);
        Qa.Current->SetBoolField(TEXT("valid_geometry"), bValid);
        if (Qa.Coverage)
        {
            const auto Coverage = Qa.Coverage->Measure(Data, *CutData, *Pose.Displayed);
            Qa.bPassed &= Coverage->GetBoolField(TEXT("complete"));
            Qa.Current->SetObjectField(TEXT("coverage"), Coverage);
        }
        const auto& Case = Cases[Qa.Case];
        const int32 Bone = Pose.Rig->Find(Case.Joint);
        const double JointDegrees = Bone == INDEX_NONE ? 0. :
            RotationDegrees(Pose.DisplayedInput.Rotations[Bone], FQuat4f::Identity);
        const double FkDegrees = Bone == INDEX_NONE ? 0. :
            RotationDegrees(Pose.Displayed->Bones[Bone].Rotation, FQuat4f::Identity);
        const bool bMotion = JointDegrees >= 2. && FkDegrees >= 2. &&
            Qa.Current->GetNumberField(TEXT("skin_motion_max_mm")) >= 1.;
        Qa.Current->SetNumberField(TEXT("target_joint_degrees"), JointDegrees);
        Qa.Current->SetNumberField(TEXT("target_fk_degrees"), FkDegrees);
        Qa.Current->SetBoolField(TEXT("motion_valid"), bMotion);
        const bool NeedsIK = Qa.Case == 3 || Qa.Case == 9;
        const bool bIK = Qa.GoalBone != INDEX_NONE &&
            Qa.Current->GetNumberField(TEXT("ik_goal_error_mm")) < 45.;
        if (NeedsIK) Qa.Current->SetBoolField(TEXT("ik_valid"), bIK);
        bool bContact = true;
        if (Case.bRoomContact || bSelfContact)
        {
            const auto Tissue = Qa.Current->GetObjectField(TEXT("tissues"))->GetObjectField(TEXT("skin"));
            bContact = Tissue->GetNumberField(bSelfContact ? TEXT("self_contact_max_delta_mm") :
                TEXT("room_contact_max_delta_mm")) >= .10;
            const int32 ExpectedProbes = Qa.Case == 8 ? 2 : Qa.Case == 9 || bSelfContact ? 1 : 0;
            bContact &= Qa.Probes.Num() == ExpectedProbes;
            for (const auto& Probe : Qa.Probes) bContact &= Probe.Count >= 3 && Probe.Maximum >= .10 && Probe.Maximum <= 55.;
            Qa.Current->SetBoolField(TEXT("contact_valid"), bContact);
        }
        Qa.bPassed &= bValid && bMotion && (!NeedsIK || bIK) && bContact;
        Qa.CaseRecords.Add(MakeShared<FJsonValueObject>(Qa.Current));
        ++Qa.Case;
        Qa.Next(EPhase::Start, Now);
    };
    const auto StartCut = [&](bool bSplit) {
        if (bSplit)
        {
            SetSectionMode(EAnatomySectionMode::Split);
            ChangePlane({1., 0., 0.}, 0., true);
        }
        else
        {
            SetSectionMode(EAnatomySectionMode::Cut);
            ChangePlane({0., 0., 1.}, .92, true);
        }
        Qa.CutRevision = Revision;
        Qa.Cut.Reset();
        Qa.Next(bSplit ? EPhase::Split : EPhase::Cut, Now);
    };

    switch (Qa.Phase)
    {
    case EPhase::Start:
        if (Qa.bCoverageOnly)
        {
            if (Qa.PepFile.IsEmpty() || !IFileManager::Get().FileExists(*Qa.PepFile))
            {
                Qa.Finish(TEXT("No usable -AnatomyPosePep fixture for coverage-only run"), Now);
                break;
            }
            Qa.BeforePep = Pose.Desired;
            ImportPoseFile(Qa.PepFile);
            Qa.Next(EPhase::Pep, Now);
            break;
        }
        if (Qa.Case == UE_ARRAY_COUNT(Cases))
        {
            if (Qa.Fixture.IsEmpty() || !IFileManager::Get().FileExists(*Qa.Fixture))
            {
                Qa.Finish(TEXT("No usable -AnatomyPoseFbx fixture"), Now);
                break;
            }
            if (const int32 Initial = SceneFor(TEXT("gallery")); Initial != INDEX_NONE) SwitchScene(Initial);
            ImportPoseFile(Qa.Fixture);
            Qa.Next(EPhase::Import, Now);
            break;
        }
        {
            const auto& Item = Cases[Qa.Case];
            const int32 Scene = SceneFor(Item.Scene);
            if (Scene == INDEX_NONE)
            {
                Qa.Finish(FString(TEXT("Missing scene: ")) + Item.Scene, Now);
                break;
            }
            Qa.Current = MakeShared<FJsonObject>();
            Qa.Current->SetStringField(TEXT("name"), Item.Name);
            Qa.Current->SetStringField(TEXT("scene"), Item.Scene);
            Qa.GoalBone = INDEX_NONE;
            Qa.Probes.Reset();
            Pose.Desired = MakeCase(*Pose.Rig, Qa.Case, Qa.Goal, Qa.GoalBone);
            if (Scene != SceneIndex) SwitchScene(Scene);
            if (Qa.Case == 5)
            {
                Pose.ContactRooms.Add(Data.Scenes[SceneIndex].Id,
                    FlatFixture(BodyRoot->GetComponentTransform(), FVector(0., -4.5, 45.), FVector2D(50., 42.5)));
                Qa.Current->SetStringField(TEXT("contact_source"), TEXT("QA flat seat"));
            }
            else if (Qa.Case == 8)
            {
                const auto& Room = Data.Scenes[SceneIndex];
                FVector Origin = Room.BodyOrigin;
                Origin.Z = 108.4;
                const FQuat Supine(FVector::ForwardVector, UE_HALF_PI);
                BodyRoot->SetWorldLocationAndRotation(Origin, Supine * FQuat(FVector::UpVector, -UE_HALF_PI));
                const auto Bones = AnatomyForwardKinematics(*Pose.Rig, Pose.Desired);
                for (const auto& Probe : {TPair<const TCHAR*, const TCHAR*>{TEXT("shoulder"), TEXT("upperarm_l")},
                    {TEXT("hip"), TEXT("thigh_l")}})
                {
                    if (const int32 Bone = Pose.Rig->Find(Probe.Value); Bones.IsValidIndex(Bone))
                        Qa.Probes.Add({Probe.Key, Bones[Bone].Head, .21f});
                }
                Qa.Current->SetStringField(TEXT("contact_source"), TEXT("exported hospital table, left side down"));
            }
            else if (Qa.Case == 9 && Qa.GoalBone != INDEX_NONE)
            {
                const auto Bones = AnatomyForwardKinematics(*Pose.Rig, Pose.Desired);
                const auto& Spec = Pose.Rig->Bones[Qa.GoalBone];
                const auto& Hand = Bones[Qa.GoalBone];
                const FVector3f Palm = Hand.Head + Hand.Rotation.RotateVector((Spec.Tail - Spec.Head) * .54f);
                FVector Table(Palm);
                Table = Table * 100. - FVector(0., 0., .7);
                Pose.ContactRooms.Add(Data.Scenes[SceneIndex].Id,
                    FlatFixture(BodyRoot->GetComponentTransform(), Table, FVector2D(8.5, 8.5)));
                Qa.Probes.Add({TEXT("palm"), Palm, .11f});
                Qa.Current->SetStringField(TEXT("contact_source"), TEXT("QA 17cm tabletop, 7mm below solved palm center"));
            }
            else if (Item.bRoomContact)
            {
                Qa.Current->SetStringField(TEXT("contact_source"), TEXT("exported hospital table environment"));
                Qa.Current->SetBoolField(TEXT("supine"), Data.Scenes[SceneIndex].bSupine);
            }
            RequestPose();
            Qa.Next(EPhase::Case, Now);
        }
        break;
    case EPhase::Case:
        if (!Settled()) break;
        Qa.Current->SetNumberField(TEXT("evaluate_ms"), Pose.Displayed->EvaluationMs);
        Qa.Current->SetNumberField(TEXT("presentation_ms"), (Now - Qa.PhaseStarted) * 1000.);
        if (Qa.GoalBone != INDEX_NONE)
            Qa.Current->SetNumberField(TEXT("ik_goal_error_mm"),
                FVector3f::Dist(Pose.Displayed->Bones[Qa.GoalBone].Head, Qa.Goal) * 1000.);
        if (const bool bSelfContact = Qa.Case == 4; Cases[Qa.Case].bRoomContact || bSelfContact)
        {
            const auto Rig = Pose.Rig;
            const auto Geometry = CutData;
            const FTransform BodyTransform = BodyRoot->GetComponentTransform();
            TSharedPtr<const FAnatomyContactRoom, ESPMode::ThreadSafe> Room;
            if (bSelfContact)
            {
                Room = Pose.ContactRooms.FindRef(Data.Scenes[SceneIndex].Id);
                const int32 Knee = Rig->Find(TEXT("calf_l"));
                if (Pose.Displayed->Bones.IsValidIndex(Knee))
                    Qa.Probes.Add({TEXT("knee"), Pose.Displayed->Bones[Knee].Head, .21f});
                Qa.Current->SetStringField(TEXT("contact_source"), TEXT("self-contact on versus off, same pose and room"));
            }
            Qa.ContactReference = Async(EAsyncExecution::ThreadPool, [Rig, Geometry, BodyTransform, Room, bSelfContact,
                Input = Pose.DisplayedInput] {
                return EvaluateAnatomyPose(*Rig, *Geometry, Input, BodyTransform, Room.Get(), -1, nullptr, !bSelfContact);
            });
            Qa.Next(EPhase::Contact, Now);
        }
        else FinishCase(nullptr);
        break;
    case EPhase::Contact:
        if (Qa.ContactReference.IsReady())
        {
            const auto Comparison = Qa.ContactReference.Get();
            FinishCase(&Comparison);
        }
        break;
    case EPhase::Import:
        if (Pose.bImporting || Pose.bEvaluating || Pose.Presented != Pose.Requested) break;
        if (!Pose.Clips.IsValidIndex(Pose.ClipIndex) || Pose.Clips[Pose.ClipIndex].DurationSeconds <= 0.)
        {
            Qa.Finish(FString(TEXT("FBX import failed or has no playable duration: ")) + Pose.Message, Now);
            break;
        }
        {
            const auto& Clip = Pose.Clips[Pose.ClipIndex];
            const auto Import = MakeShared<FJsonObject>();
            Import->SetStringField(TEXT("name"), Clip.Name);
            Import->SetNumberField(TEXT("clip_count"), Pose.Clips.Num());
            Import->SetNumberField(TEXT("matched_bones"), Pose.DetectedBones.Num());
            Import->SetNumberField(TEXT("source_nodes"), Pose.SourceNodes.Num());
            Import->SetNumberField(TEXT("tracks"), Clip.Tracks.Num());
            Import->SetNumberField(TEXT("duration_seconds"), Clip.DurationSeconds);
            Qa.Root->SetObjectField(TEXT("fbx"), Import);
        }
        Qa.Seen = Pose.Displayed ? Pose.Displayed->Revision : -1;
        Qa.PlaybackStart = Now;
        if (FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseTestPuppetPlayback"))) SetPuppetMode(true);
        SetPosePlaying(true);
        Qa.Next(EPhase::Playback, Now);
        break;
    case EPhase::Playback:
    {
        const bool bNewPreview = Pose.bPlaying && Pose.Displayed && Pose.Displayed->bPreview &&
            Qa.Seen != Pose.Displayed->Revision;
        if (bNewPreview && Qa.Evaluation.Num() < PlaybackFrames)
        {
            if (bPuppetMode) Qa.PlaybackRigidError = FMath::Max(Qa.PlaybackRigidError, Puppet.RigidTriangleError());
            Qa.Seen = Pose.Displayed->Revision;
            Qa.Evaluation.Add(Pose.Displayed->EvaluationMs);
            Qa.FrameTimes.Add(Pose.DisplayedTime);
            if (Qa.PreviousFrame > 0.) Qa.Cadence.Add((Pose.LastPresented - Qa.PreviousFrame) * 1000.);
            Qa.PreviousFrame = Pose.LastPresented;
            const auto& Bones = Pose.Displayed->Bones;
            const auto& Skin = Pose.Displayed->Parts[Qa.SkinPart].Surface.Positions;
            const int32 Stride = FMath::Max(1, Skin.Num() / 128);
            if (Qa.PlaybackInitialRotations.IsEmpty())
            {
                for (const auto& Bone : Bones) Qa.PlaybackInitialRotations.Add(Bone.Rotation);
                for (int32 Point = 0; Point < Skin.Num(); Point += Stride) Qa.PlaybackInitialSkin.Add(Skin[Point]);
            }
            else
            {
                for (int32 Index = 0; Index < Bones.Num(); ++Index)
                    Qa.PlaybackMaxRotation = FMath::Max(Qa.PlaybackMaxRotation,
                        RotationDegrees(Bones[Index].Rotation, Qa.PlaybackInitialRotations[Index]));
                for (int32 Point = 0, Sample = 0; Point < Skin.Num(); Point += Stride, ++Sample)
                    Qa.PlaybackSkinMove = FMath::Max(Qa.PlaybackSkinMove,
                        1000. * FVector3f::Dist(Skin[Point], Qa.PlaybackInitialSkin[Sample]));
            }
        }
        const double Duration = Pose.Clips[Pose.ClipIndex].DurationSeconds;
        if (Qa.Evaluation.Num() == PlaybackFrames && bNewPreview &&
            Pose.DisplayedTime > .2 * Duration && Pose.DisplayedTime < .8 * Duration)
        {
            Qa.LatchedClipSeconds = Pose.DisplayedTime;
            Qa.LatchedPreviewRevision = Pose.Displayed->Revision;
            const bool bWasPlaying = Pose.bPlaying;
            SetPosePlaying(false);
            auto Playback = MakeShared<FJsonObject>();
            Playback->SetObjectField(TEXT("evaluate_ms"), Statistics(Qa.Evaluation));
            Playback->SetObjectField(TEXT("presentation_interval_ms"), Statistics(Qa.Cadence));
            Playback->SetNumberField(TEXT("observed_frames"), Qa.Evaluation.Num());
            Playback->SetNumberField(TEXT("replays"), Qa.Cycles);
            Playback->SetNumberField(TEXT("wall_seconds"), Qa.PreviousFrame - Qa.PlaybackStart);
            Playback->SetBoolField(TEXT("paused_during_active_playback"), bWasPlaying && !Pose.bPlaying);
            Playback->SetNumberField(TEXT("pause_request_clip_seconds"), Qa.LatchedClipSeconds);
            Playback->SetNumberField(TEXT("pause_request_preview_revision"), Qa.LatchedPreviewRevision);
            Qa.bPassed &= bWasPlaying && !Pose.bPlaying;
            Playback->SetNumberField(TEXT("max_joint_rotation_change_degrees"), Qa.PlaybackMaxRotation);
            Playback->SetNumberField(TEXT("max_skin_motion_mm"), Qa.PlaybackSkinMove);
            Playback->SetBoolField(TEXT("puppet_playback"), bPuppetMode);
            Playback->SetNumberField(TEXT("puppet_max_relative_triangle_error"), Qa.PlaybackRigidError);
            if (FParse::Param(FCommandLine::Get(), TEXT("AnatomyPoseTestPuppetPlayback")))
                Qa.bPassed &= bPuppetMode && Puppet.IsBuilt() && Qa.PlaybackRigidError <= .001;
            const bool bMotion = Qa.PlaybackMaxRotation >= 1. && Qa.PlaybackSkinMove >= 1.;
            Playback->SetBoolField(TEXT("motion_valid"), bMotion);
            Qa.bPassed &= bMotion;
            Playback->SetNumberField(TEXT("mean_observed_fps"), (Qa.Evaluation.Num() - 1) /
                FMath::Max(UE_SMALL_NUMBER, Qa.Cadence.IsEmpty() ? 0. : (Qa.PreviousFrame - Qa.PlaybackStart)));
            const auto PlaybackTimes = Statistics(Qa.FrameTimes);
            Playback->SetObjectField(TEXT("sampled_clip_seconds"), PlaybackTimes);
            Qa.Root->SetObjectField(TEXT("playback"), Playback);
            Qa.Next(EPhase::Pause, Now);
        }
        else if (!Pose.bPlaying && Settled())
        {
            ++Qa.Cycles;
            SetPosePlaying(true);
        }
        break;
    }
    case EPhase::Pause:
        if (Settled())
        {
            Qa.PausedPoseRevision = Pose.Displayed->Revision;
            const bool bLatched = FMath::IsNearlyEqual(Pose.DisplayedTime, Qa.LatchedClipSeconds, 1.e-6);
            const bool bFreshFullPose = Qa.PausedPoseRevision > Qa.LatchedPreviewRevision;
            const auto Playback = Qa.Root->GetObjectField(TEXT("playback"));
            Playback->SetNumberField(TEXT("paused_pose_revision"), Qa.PausedPoseRevision);
            Playback->SetNumberField(TEXT("paused_clip_seconds"), Pose.DisplayedTime);
            Playback->SetBoolField(TEXT("pause_latched_same_time"), bLatched);
            Playback->SetBoolField(TEXT("pause_rebuilt_full_pose"), bFreshFullPose);
            Qa.bPassed &= bLatched && bFreshFullPose;
            SetApproxFill(true);
            StartCut(false);
        }
        break;
    case EPhase::Cut:
    case EPhase::Split:
        if (Qa.Cut)
        {
            Qa.CutRecords.Add(MakeShared<FJsonValueObject>(Qa.Cut));
            if (Qa.Phase == EPhase::Cut) StartCut(true);
            else
            {
                SetSectionMode(EAnatomySectionMode::Off);
                StepPoseClip(1);
                Qa.Next(EPhase::Step, Now);
            }
        }
        break;
    case EPhase::Step:
        if (Settled())
        {
            const double Expected = FMath::Min(Pose.Clips[Pose.ClipIndex].DurationSeconds, Qa.LatchedClipSeconds + 1. / 60.);
            const bool bCorrect = !Pose.bPlaying && Pose.Displayed->Revision > Qa.PausedPoseRevision &&
                FMath::IsNearlyEqual(Pose.DisplayedTime, Expected, 1.e-6) && Pose.DisplayedTime > Qa.LatchedClipSeconds;
            const auto Step = MakeShared<FJsonObject>();
            Step->SetNumberField(TEXT("expected_clip_seconds"), Expected);
            Step->SetNumberField(TEXT("actual_clip_seconds"), Pose.DisplayedTime);
            Step->SetNumberField(TEXT("pose_revision"), Pose.Displayed->Revision);
            Step->SetBoolField(TEXT("valid"), bCorrect);
            Qa.Root->SetObjectField(TEXT("single_step"), Step);
            Qa.bPassed &= bCorrect;
            if (Qa.PepFile.IsEmpty())
            {
                if (Qa.bArticulationSweep)
                {
                    const auto Room = Pose.ContactRooms.FindRef(Data.Scenes[SceneIndex].Id);
                    Qa.bPassed &= MeasureArticulationCoverage(Data, *Pose.Rig, *CutData, BodyRoot->GetComponentTransform(),
                        Room.Get(), *Qa.Coverage, *Qa.Root);
                }
                Qa.Finish(FString(), Now);
            }
            else
            {
                Qa.BeforePep = Pose.DisplayedInput;
                ImportPoseFile(Qa.PepFile);
                Qa.Next(EPhase::Pep, Now);
            }
        }
        break;
    case EPhase::Pep:
        if (Pose.bImporting || !Settled()) break;
        if (!Pose.Clips.IsValidIndex(Pose.ClipIndex) || !Pose.Clips[Pose.ClipIndex].bIsPep)
        {
            Qa.Finish(FString(TEXT("PEP import failed: ")) + Pose.Message, Now);
            break;
        }
        {
            const auto& Clip = Pose.Clips[Pose.ClipIndex];
            auto Pep = MakeShared<FJsonObject>();
            TBitArray<> Mapped(false, Pose.Rig->Bones.Num());
            for (const auto& Track : Clip.Tracks)
                if (const int32 Bone = Pose.Rig->Find(AnatomyHumanoidJointName(Track.Joint)); Bone != INDEX_NONE)
                    Mapped[Bone] = true;
            int32 ChangedJointCount = 0;
            double UnmappedChange = 0.;
            for (int32 Index = 0; Index < Mapped.Num(); ++Index)
            {
                const double Motion = RotationDegrees(Qa.BeforePep.Rotations[Index], Pose.DisplayedInput.Rotations[Index]);
                if (Mapped[Index]) ChangedJointCount += Motion > 2.;
                else UnmappedChange = FMath::Max(UnmappedChange, Clip.bFullPep ?
                    RotationDegrees(FQuat4f::Identity, Pose.DisplayedInput.Rotations[Index]) : Motion);
            }
            const bool bStatic = Clip.DurationSeconds == 0. && !Pose.bPlaying && Pose.DisplayedTime == 0.;
            Pep->SetNumberField(TEXT("matched_joints"), Clip.Tracks.Num());
            Pep->SetNumberField(TEXT("changed_joints"), ChangedJointCount);
            Pep->SetNumberField(TEXT("unmapped_change_deg"), UnmappedChange);
            Pep->SetBoolField(TEXT("static_pose"), bStatic);
            Pep->SetBoolField(TEXT("preserved_model_translation"), Qa.BeforePep.Translation.Equals(Pose.DisplayedInput.Translation));
            Pep->SetBoolField(TEXT("full_pep"), Clip.bFullPep);
            if (Qa.Coverage)
            {
                // The live case above validates partial PEP layered over a prior FBX pose.
                // Also audit the screenshot workflow: the same PEP applied to a reset model.
                FAnatomyPose Isolated;
                Isolated.Rotations.Init(FQuat4f::Identity, Pose.Rig->Bones.Num());
                Isolated.bNeutral = false;
                for (int32 Index = 0; Index < Mapped.Num(); ++Index)
                    if (Mapped[Index]) Isolated.Rotations[Index] = Pose.DisplayedInput.Rotations[Index];
                const FTransform BodyTransform = BodyRoot->GetComponentTransform();
                const auto Room = Pose.ContactRooms.FindRef(Data.Scenes[SceneIndex].Id);
                const auto FromRest = EvaluateAnatomyPose(*Pose.Rig, *CutData, Isolated, BodyTransform, Room.Get(), -1);
                DumpSettledSkinMesh(TEXT("imported_pep"), *Pose.Rig, FromRest);
                const auto Coverage = Qa.Coverage->Measure(Data, *CutData, FromRest);
                Qa.bPassed &= Coverage->GetBoolField(TEXT("complete"));
                Pep->SetObjectField(TEXT("coverage_from_rest"), Coverage);
                FAnatomyPose Wrists;
                Wrists.Rotations.Init(FQuat4f::Identity, Pose.Rig->Bones.Num());
                Wrists.bNeutral = false;
                RotateBone(*Pose.Rig, Wrists, TEXT("hand_l"), FVector3f::YAxisVector, 53.f);
                RotateBone(*Pose.Rig, Wrists, TEXT("hand_r"), FVector3f::YAxisVector, 50.f);
                for (const TCHAR* Finger : {TEXT("thumb_02_l"), TEXT("index_03_l"), TEXT("middle_03_r"), TEXT("pinky_03_r")})
                    FlexBone(*Pose.Rig, Wrists, Finger, 64.f);
                const auto WristFrame = EvaluateAnatomyPose(*Pose.Rig, *CutData, Wrists, BodyTransform, Room.Get(), -1);
                const auto WristCoverage = Qa.Coverage->Measure(Data, *CutData, WristFrame);
                Qa.bPassed &= WristCoverage->GetBoolField(TEXT("complete"));
                Qa.Root->SetObjectField(TEXT("wrist_finger_coverage"), WristCoverage);
                if (Qa.bArticulationSweep)
                    Qa.bPassed &= MeasureArticulationCoverage(Data, *Pose.Rig, *CutData, BodyTransform, Room.Get(), *Qa.Coverage, *Qa.Root);
            }
            Qa.Root->SetObjectField(TEXT("pep"), Pep);
            Qa.bPassed &= ChangedJointCount > 0 && UnmappedChange < .15 && bStatic &&
                (Clip.bFullPep ? Pose.DisplayedInput.Translation.IsNearlyZero() : Pep->GetBoolField(TEXT("preserved_model_translation")));
            Qa.Finish(FString(), Now);
        }
        break;
    case EPhase::Done:
        break;
    }
}
