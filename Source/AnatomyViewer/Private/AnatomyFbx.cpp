#include "AnatomyFbx.h"

#include "Algo/BinarySearch.h"
#include "Algo/Unique.h"
#include "HAL/FileManager.h"
#include "Misc/Paths.h"
#include "Serialization/Archive.h"
#include "ThirdParty/ufbx.h"

#include <memory>

namespace
{
using EJoint = EAnatomyHumanoidJoint;
constexpr int32 JointCount = static_cast<int32>(EJoint::Count);

struct FJointNames
{
    const TCHAR* Name;
    const TCHAR* Aliases;
};

const FJointNames JointNames[] = {
    {TEXT("pelvis"),      TEXT("pelvis hips hip")},
    {TEXT("spine"),       TEXT("spine01 spine lowerback spine1 abdomen abdomenlower")},
    {TEXT("chest"),       TEXT("chest spine03 spine2 spine02 spine3 upperchest thorax spine04 abdomenupper")},
    {TEXT("neck"),        TEXT("neck neck01 neck1 necklower")},
    {TEXT("head"),        TEXT("head")},
    {TEXT("clavicle_l"),  TEXT("claviclel leftclavicle lclavicle leftshoulder lshoulder lcollar leftcollar")},
    {TEXT("upperarm_l"),  TEXT("upperarml leftupperarm leftarm lupperarm larm lhumerus")},
    {TEXT("forearm_l"),   TEXT("lowerarml forearml leftforearm leftlowerarm lforearm llowerarm")},
    {TEXT("hand_l"),      TEXT("handl lefthand lhand leftwrist lwrist")},
    {TEXT("clavicle_r"),  TEXT("clavicler rightclavicle rclavicle rightshoulder rshoulder rcollar rightcollar")},
    {TEXT("upperarm_r"),  TEXT("upperarmr rightupperarm rightarm rupperarm rarm rhumerus")},
    {TEXT("forearm_r"),   TEXT("lowerarmr forearmr rightforearm rightlowerarm rforearm rlowerarm")},
    {TEXT("hand_r"),      TEXT("handr righthand rhand rightwrist rwrist")},
    {TEXT("thigh_l"),     TEXT("thighl leftthigh leftupleg leftupperleg lthigh lhip leftfemur lfemur lthighbend")},
    {TEXT("calf_l"),      TEXT("calfl leftcalf leftleg leftlowerleg leftshin lcalf lshin ltibia lshins")},
    {TEXT("foot_l"),      TEXT("footl leftfoot lfoot leftankle lankle")},
    {TEXT("toe_l"),       TEXT("toel balll lefttoebase lefttoe ltoe ltoebase")},
    {TEXT("thigh_r"),     TEXT("thighr rightthigh rightupleg rightupperleg rthigh rhip rightfemur rfemur rthighbend")},
    {TEXT("calf_r"),      TEXT("calfr rightcalf rightleg rightlowerleg rightshin rcalf rshin rtibia rshins")},
    {TEXT("foot_r"),      TEXT("footr rightfoot rfoot rightankle rankle")},
    {TEXT("toe_r"),       TEXT("toer ballr righttoebase righttoe rtoe rtoebase")},
    {TEXT("spine_02"),    TEXT("")},
};
static_assert(UE_ARRAY_COUNT(JointNames) == JointCount);

struct FSourceBone
{
    const ufbx_node* Node = nullptr;
    FString Name;
    FString Path;
    FString Alias;
};

using FBoneMap = TMap<EJoint, const ufbx_node*>;
using FTrackMap = TMap<uint32, const ufbx_baked_node*>;

FString Decode(ufbx_string String)
{
    if (!String.length || String.length > MAX_int32) return {};
    const FUTF8ToTCHAR Converted(String.data, static_cast<int32>(String.length));
    return FString(Converted.Length(), Converted.Get());
}

FString NormalizedAlias(FString Name)
{
    int32 Separator = INDEX_NONE;
    if (Name.FindLastChar(TEXT(':'), Separator)) Name.RightChopInline(Separator + 1);
    FString Result;
    for (const TCHAR Character : Name)
    {
        if (FChar::IsAlnum(Character)) Result.AppendChar(FChar::ToLower(Character));
    }
    for (const TCHAR* Prefix : {TEXT("mixamorig"), TEXT("valvebipedbip01"), TEXT("bip001"), TEXT("bip01"), TEXT("def")})
    {
        if (Result.StartsWith(Prefix))
        {
            Result.RightChopInline(FCString::Strlen(Prefix));
            break;
        }
    }
    return Result;
}

FString NodePath(const ufbx_node* Node)
{
    TArray<FString, TInlineAllocator<16>> Components;
    for (; Node && !Node->is_root; Node = Node->parent)
    {
        FString Name = Decode(Node->name).Replace(TEXT("%"), TEXT("%25")).Replace(TEXT("/"), TEXT("%2F"));
        Components.Add(Name.IsEmpty() ? FString::Printf(TEXT("[%u]"), Node->typed_id) : MoveTemp(Name));
    }
    FString Path;
    for (int32 Index = Components.Num() - 1; Index >= 0; --Index)
    {
        Path += TEXT("/");
        Path += Components[Index];
    }
    return Path;
}

TArray<FSourceBone> FindSourceBones(const ufbx_scene& Scene)
{
    TArray<FSourceBone> Bones;
    TMap<FString, int32> PathCounts;
    for (const ufbx_node* Node : Scene.nodes)
    {
        // Exporters can represent bones as null nodes instead of LimbNode attributes.
        if (Node->is_root || (!Node->bone && (Node->mesh || Node->camera || Node->light))) continue;
        FString Name = Decode(Node->name);
        if (Name.IsEmpty()) continue;
        FString Path = NodePath(Node);
        ++PathCounts.FindOrAdd(Path);
        FString Alias = NormalizedAlias(Name);
        Bones.Add({Node, MoveTemp(Name), MoveTemp(Path), MoveTemp(Alias)});
    }
    for (FSourceBone& Bone : Bones)
    {
        if (PathCounts.FindRef(Bone.Path) > 1) Bone.Path += FString::Printf(TEXT(" [%u]"), Bone.Node->typed_id);
    }
    return Bones;
}

bool MatchBones(const TArray<FSourceBone>& Bones, const TMap<EJoint, FString>* Overrides,
    FBoneMap& Map, FAnatomyFbxImportReport* Report, FString& Error)
{
    TSet<const ufbx_node*> Used;
    auto Assign = [&](EJoint Joint, const FSourceBone& Bone)
    {
        Map.Add(Joint, Bone.Node);
        Used.Add(Bone.Node);
        if (Report) Report->MappedBones.Add(Joint, Bone.Path);
    };
    if (Report)
    {
        Report->AvailableNodes.Reserve(Bones.Num());
        for (const FSourceBone& Bone : Bones) Report->AvailableNodes.Add(Bone.Path);
        Report->AvailableNodes.Sort();
    }
    if (Overrides)
    {
        for (const auto& Entry : *Overrides)
        {
            if (Entry.Value.IsEmpty()) continue;
            const FSourceBone* Match = Bones.FindByPredicate([&Entry](const FSourceBone& Bone) { return Entry.Value == Bone.Path; });
            if (!Match)
            {
                for (const FSourceBone& Bone : Bones)
                {
                    if (Entry.Value != Bone.Name) continue;
                    if (Match)
                    {
                        Error = FString::Printf(TEXT("骨骼名称重复，请选择完整路径：%s"), *Entry.Value);
                        return false;
                    }
                    Match = &Bone;
                }
            }
            if (!Match || Used.Contains(Match->Node) || Entry.Key >= EJoint::Count)
            {
                Error = FString::Printf(TEXT("骨骼映射无效或重复：%s"), *Entry.Value);
                return false;
            }
            Assign(Entry.Key, *Match);
        }
    }
    for (int32 Index = 0; Index < JointCount; ++Index)
    {
        const EJoint Joint = static_cast<EJoint>(Index);
        if (Overrides && Overrides->Contains(Joint)) continue;
        TArray<FString> Aliases;
        FString(JointNames[Index].Aliases).ParseIntoArrayWS(Aliases);
        for (const FString& Alias : Aliases)
        {
            const FSourceBone* Match = nullptr;
            for (const FSourceBone& Bone : Bones)
            {
                if (Bone.Alias != Alias || Used.Contains(Bone.Node)) continue;
                if (Match) { Match = nullptr; break; }
                Match = &Bone;
            }
            if (!Match) continue;
            Assign(Joint, *Match);
            break;
        }
    }
    return true;
}

FQuat ToQuaternion(ufbx_quat Source)
{
    const FQuat Rotation(Source.x, Source.y, Source.z, Source.w);
    return Rotation.ContainsNaN() ? FQuat::Identity : Rotation.GetNormalized();
}

FQuat ReferenceRotation(const ufbx_node* Node)
{
    if (!Node) return FQuat::Identity;
    const ufbx_bone_pose* Bind = Node->bind_pose ? ufbx_get_bone_pose(Node->bind_pose, Node) : nullptr;
    return ToQuaternion(ufbx_matrix_to_transform(Bind ? &Bind->bone_to_world : &Node->node_to_world).rotation);
}

ufbx_transform SampleLocal(const ufbx_node& Node, const FTrackMap& Tracks, double Time)
{
    ufbx_transform Value = Node.local_transform;
    if (const ufbx_baked_node* Keys = Tracks.FindRef(Node.typed_id))
    {
        if (Keys->rotation_keys.count) Value.rotation = ufbx_evaluate_baked_quat(Keys->rotation_keys, Time);
        if (Keys->translation_keys.count) Value.translation = ufbx_evaluate_baked_vec3(Keys->translation_keys, Time);
        if (Keys->scale_keys.count) Value.scale = ufbx_evaluate_baked_vec3(Keys->scale_keys, Time);
    }
    return Value;
}

using FBoneChain = TArray<const ufbx_node*, TInlineAllocator<16>>;

FBoneChain BoneChain(const ufbx_node* Last, const ufbx_node* Stop)
{
    FBoneChain Result;
    for (const ufbx_node* Node = Last; Node && Node != Stop; Node = Node->parent) Result.Add(Node);
    return Result;
}

ufbx_matrix SampleChain(const FBoneChain& Chain, const FTrackMap& Tracks, double Time)
{
    ufbx_matrix Result = ufbx_identity_matrix;
    for (int32 Index = Chain.Num() - 1; Index >= 0; --Index)
    {
        const ufbx_transform Local = SampleLocal(*Chain[Index], Tracks, Time);
        const ufbx_matrix LocalMatrix = ufbx_transform_to_matrix(&Local);
        Result = ufbx_matrix_mul(&Result, &LocalMatrix);
    }
    return Result;
}

template <typename KeyList>
void AppendTimes(TArray<double>& Times, KeyList Keys, double Start, double End)
{
    for (const auto& Key : Keys)
    {
        if (Key.time > Start && Key.time < End) Times.Add(Key.time);
    }
}

TArray<double> TrackTimes(const FBoneChain& Chain, const FTrackMap& Tracks, double Start, double End, bool bHeight)
{
    TArray<double> Times{Start};
    if (End > Start) Times.Add(End);
    for (const ufbx_node* Node : Chain)
    {
        const ufbx_baked_node* Track = Tracks.FindRef(Node->typed_id);
        if (!Track) continue;
        AppendTimes(Times, Track->rotation_keys, Start, End);
        AppendTimes(Times, Track->scale_keys, Start, End);
        if (bHeight) AppendTimes(Times, Track->translation_keys, Start, End);
    }
    Times.Sort();
    Times.SetNum(Algo::Unique(Times), EAllowShrinking::No);
    return Times;
}

bool MakeClip(const ufbx_baked_anim& Bake, const FBoneMap& Bones, FAnatomyFbxClip& Clip)
{
    FTrackMap Tracks;
    for (const auto& Node : Bake.nodes) Tracks.Add(Node.typed_id, &Node);
    TSet<const ufbx_node*> MappedNodes;
    for (const auto& Bone : Bones) MappedNodes.Add(Bone.Value);

    double Start = Bake.playback_time_begin;
    double End = Bake.playback_time_end;
    if (End <= Start && Bake.key_time_max >= Bake.key_time_min)
    {
        Start = Bake.key_time_min;
        End = Bake.key_time_max;
    }
    if (!FMath::IsFinite(Start) || !FMath::IsFinite(End) || End < Start) return false;
    Clip.DurationSeconds = End - Start;

    bool bHasKeys = false;
    for (int32 Index = 0; Index < JointCount; ++Index)
    {
        const EJoint Joint = static_cast<EJoint>(Index);
        const ufbx_node* Source = Bones.FindRef(Joint);
        if (!Source) continue;
        const ufbx_node* Parent = Source->parent;
        while (Parent && !MappedNodes.Contains(Parent)) Parent = Parent->parent;
        const FBoneChain Chain = BoneChain(Source, Parent);
        for (const ufbx_node* Node : Chain) bHasKeys |= Tracks.Contains(Node->typed_id);

        const FQuat ParentRest = ReferenceRotation(Parent);
        const FQuat JointRestInverse = ReferenceRotation(Source).Inverse();
        FAnatomyFbxTrack& Track = Clip.Tracks.AddDefaulted_GetRef();
        Track.Joint = Joint;
        Track.SourceBone = NodePath(Source);
        for (const double Time : TrackTimes(Chain, Tracks, Start, End, false))
        {
            const ufbx_matrix Local = SampleChain(Chain, Tracks, Time);
            const FQuat AnimatedLocal = ToQuaternion(ufbx_matrix_to_transform(&Local).rotation);
            const FQuat Delta = (ParentRest * AnimatedLocal * JointRestInverse).GetNormalized();
            Track.Keys.Add({Time - Start, Delta});
        }
    }
    if (const ufbx_node* Pelvis = Bones.FindRef(EJoint::Pelvis))
    {
        const FBoneChain Chain = BoneChain(Pelvis, nullptr);
        const double Initial = SampleChain(Chain, Tracks, Start).cols[3].z;
        for (const double Time : TrackTimes(Chain, Tracks, Start, End, true))
        {
            const double Z = SampleChain(Chain, Tracks, Time).cols[3].z;
            if (FMath::IsFinite(Z) && FMath::IsFinite(Initial)) Clip.PelvisHeight.Add({Time - Start, Z - Initial});
        }
    }
    return bHasKeys;
}

template <typename Key, typename Blend>
auto Sample(const TArray<Key>& Keys, double Seconds, Blend BlendValues)
{
    const int32 Next = Algo::UpperBoundBy(Keys, Seconds, &Key::Seconds);
    const int32 Low = FMath::Max(Next - 1, 0);
    const int32 High = FMath::Min(Next, Keys.Num() - 1);
    const double Alpha = High == Low ? 0. : (Seconds - Keys[Low].Seconds) / (Keys[High].Seconds - Keys[Low].Seconds);
    return BlendValues(Keys[Low], Keys[High], Alpha);
}

size_t ReadFbx(void* User, void* Data, size_t Size)
{
    FArchive& File = *static_cast<FArchive*>(User);
    const int64 Count = FMath::Min(static_cast<int64>(Size), File.TotalSize() - File.Tell());
    if (Count > 0) File.Serialize(Data, Count);
    return File.IsError() ? SIZE_MAX : static_cast<size_t>(FMath::Max<int64>(Count, 0));
}

FString FbxError(const ufbx_error& Error)
{
    char Details[512]{};
    ufbx_format_error(Details, sizeof(Details), &Error);
    return FString(UTF8_TO_TCHAR(Details)).TrimStartAndEnd();
}
}

const TCHAR* AnatomyHumanoidJointName(EAnatomyHumanoidJoint Joint)
{
    return Joint < EJoint::Count ? JointNames[static_cast<int32>(Joint)].Name : TEXT("");
}

bool FAnatomyFbxClip::SampleRotation(EAnatomyHumanoidJoint Joint, double Seconds, FQuat& Out) const
{
    const FAnatomyFbxTrack* Track = Tracks.FindByPredicate([Joint](const FAnatomyFbxTrack& Item) { return Item.Joint == Joint; });
    if (!Track || Track->Keys.IsEmpty() || !FMath::IsFinite(Seconds)) return false;
    Out = Sample(Track->Keys, Seconds, [](const auto& A, const auto& B, double Alpha)
    {
        return FQuat::Slerp(A.Rotation, B.Rotation, Alpha);
    });
    return true;
}

double FAnatomyFbxClip::SamplePelvisHeightCm(double Seconds) const
{
    if (PelvisHeight.IsEmpty() || !FMath::IsFinite(Seconds)) return 0.;
    return Sample(PelvisHeight, Seconds, [](const auto& A, const auto& B, double Alpha)
    {
        return FMath::Lerp(A.HeightCm, B.HeightCm, Alpha);
    });
}

bool LoadAnatomyFbxAnimations(const FString& Filename, TArray<FAnatomyFbxClip>& Out, FString& Error,
    const TMap<EAnatomyHumanoidJoint, FString>* Overrides, FAnatomyFbxImportReport* Report)
{
    Out.Reset();
    Error.Reset();
    if (Report) *Report = {};
    if (!FPaths::GetExtension(Filename).Equals(TEXT("fbx"), ESearchCase::IgnoreCase))
    {
        Error = TEXT("请选择 FBX 动作文件。");
        return false;
    }
    TUniquePtr<FArchive> File(IFileManager::Get().CreateFileReader(*Filename));
    if (!File)
    {
        Error = TEXT("无法打开 FBX 文件。");
        return false;
    }
    ufbx_stream Stream{};
    Stream.read_fn = ReadFbx;
    Stream.user = File.Get();
    ufbx_load_opts Options{};
    Options.no_format_from_extension = true;
    Options.ignore_geometry = true;
    Options.ignore_embedded = true;
    Options.skip_skin_vertices = true;
    Options.node_depth_limit = 256;
    Options.temp_allocator.memory_limit = 512ull * 1024 * 1024;
    Options.result_allocator.memory_limit = Options.temp_allocator.memory_limit;
    Options.target_axes = {UFBX_COORDINATE_AXIS_POSITIVE_Y, UFBX_COORDINATE_AXIS_POSITIVE_Z, UFBX_COORDINATE_AXIS_NEGATIVE_X};
    Options.target_unit_meters = .01;
    Options.space_conversion = UFBX_SPACE_CONVERSION_ADJUST_TRANSFORMS;
    Options.handedness_conversion_axis = UFBX_MIRROR_AXIS_Y;
    Options.inherit_mode_handling = UFBX_INHERIT_MODE_HANDLING_HELPER_NODES;
    ufbx_error Details{};
    const std::unique_ptr<ufbx_scene, decltype(&ufbx_free_scene)> Scene(ufbx_load_stream(&Stream, &Options, &Details), ufbx_free_scene);
    File.Reset();
    if (!Scene)
    {
        Error = TEXT("无法读取 FBX：") + FbxError(Details);
        return false;
    }
    if (Scene->metadata.file_format != UFBX_FILE_FORMAT_FBX)
    {
        Error = TEXT("文件内容不是有效的 FBX 格式。");
        return false;
    }
    if (!Scene->anim_curves.count)
    {
        Error = TEXT("FBX 无可播放动画。文件中没有动画关键帧。");
        return false;
    }
    FBoneMap Bones;
    if (!MatchBones(FindSourceBones(*Scene), Overrides, Bones, Report, Error)) return false;
    if (Bones.IsEmpty())
    {
        Error = TEXT("没有找到可匹配的人体骨骼。可尝试手动映射骨骼。");
        return false;
    }
    ufbx_bake_opts BakeOptions{};
    BakeOptions.temp_allocator.memory_limit = Options.temp_allocator.memory_limit;
    BakeOptions.result_allocator.memory_limit = Options.result_allocator.memory_limit;
    BakeOptions.resample_rate = 60.;
    FString BakeFailure;
    const auto ImportTake = [&](const ufbx_anim& Anim, FString Name)
    {
        const std::unique_ptr<ufbx_baked_anim, decltype(&ufbx_free_baked_anim)> Bake(
            ufbx_bake_anim(Scene.get(), &Anim, &BakeOptions, &Details), ufbx_free_baked_anim);
        if (!Bake)
        {
            BakeFailure = FbxError(Details);
            return;
        }
        FAnatomyFbxClip Clip;
        Clip.Name = Name.IsEmpty() ? FPaths::GetBaseFilename(Filename) : MoveTemp(Name);
        if (MakeClip(*Bake, Bones, Clip)) Out.Add(MoveTemp(Clip));
    };
    for (const ufbx_anim_stack* Stack : Scene->anim_stacks)
    {
        if (Stack->anim) ImportTake(*Stack->anim, Decode(Stack->name));
    }
    if (!Scene->anim_stacks.count && Scene->anim) ImportTake(*Scene->anim, {});
    if (!Out.IsEmpty()) return true;
    Error = BakeFailure.IsEmpty() ? TEXT("FBX 无可播放动画。需要已映射骨骼的动作关键帧。") : TEXT("无法读取动作轨道：") + BakeFailure;
    return false;
}
