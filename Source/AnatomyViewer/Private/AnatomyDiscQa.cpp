#include "AnatomyRuntime.h"
#include "AnatomyLanguage.h"
#include "Components/SceneComponent.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformMisc.h"
#include "UnrealClient.h"
#include "AnatomyViewerMode.h"
#include "ProceduralMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Engine/GameViewportClient.h"

void FAnatomyViewerRuntime::TickDiscQa()
{
    static const FString dir=[] { FString path; FParse::Value(FCommandLine::Get(),TEXT("AnatomyDiscQA="),path); return path; }();
    if(dir.IsEmpty() || FPaths::IsRelative(dir) || !Pose.Rig || !Camera || !BodyRoot || bAutoQuality)return;
    static UProceduralMeshComponent* wire=nullptr;
    static int step=0,phase=0;
    static double since=0.;
    static FString image, report;
    const TCHAR* names[]{TEXT("baseline"),TEXT("forearm-hide"),TEXT("forearm-flip"),TEXT("thigh-completed"),
        TEXT("thigh-covered"),TEXT("torso-partial"),TEXT("four-planes"),TEXT("adjust-first-gap"),TEXT("remove-plane"),TEXT("closed-gap"),
        TEXT("chinese"),TEXT("english"),TEXT("japanese"),TEXT("korean"),TEXT("crossed-legs"),TEXT("intersecting-hide"),TEXT("intersecting-wire"),TEXT("torso-enlarged"),TEXT("disc-miss"),
        TEXT("main-offset-cut"),TEXT("main-plus-local-cut"),TEXT("main-plus-local-split"),TEXT("main-split"),TEXT("lobules-only"),TEXT("fat-only")};
    if(step>=UE_ARRAY_COUNT(names))return;
    if(phase==0)
    {
        if(!step)
        {
            report=FString::Printf(TEXT("initial_fill=%d initial_language=%d\n"),bShowApproxFill?1:0,CurrentAnatomyLanguage());
            report+=FString::Printf(TEXT("initial_breast_fat=%d initial_breast_gland=%d\n"),
                LayerVisibility.FindRef(TEXT("breast_fat")),LayerVisibility.FindRef(TEXT("breast_gland")));
            IFileManager::Get().MakeDirectory(*dir,true);
            const int studio=Data.Scenes.IndexOfByPredicate([](const auto& s){return s.Id==TEXT("studio");});
            SwitchScene(studio);
            Yaw=-90.;Pitch=-7.;Range=325.;
            LookAt=BodyRoot->GetComponentTransform().TransformPosition(FVector(0.,0.,91.)); UpdateCamera();
        }
        auto blade=[&](FVector pivot,FVector n,double radius,EAnatomySectionMode mode){
            CutPivot=pivot;SetDiscRadius(radius);SetSectionMode(mode);
            ChangePlane({n.X,n.Y,n.Z},FVector::DotProduct(pivot,n),true);
        };
        switch(step)
        {
        case 0: SetSectionMode(EAnatomySectionMode::Off);break;
        case 1: AddDisc();SetCutGuideVisible(false);SetPuppetMode(true);blade({.57,.063,1.42},{1,0,0},5.,EAnatomySectionMode::Cut);break;
        case 2: ChangePlane({-1,0,0},-.57,true);break;
        case 3: blade({.114,.003,.72},{0,0,-1},4.,EAnatomySectionMode::Split);break;
        case 4: SetDiscRadius(11.);break;
        case 5: blade({0.,-.03,1.19},{0,0,1},4.,EAnatomySectionMode::Split);break;
        case 6:
            blade({.114,.003,.72},{0,0,-1},5.,EAnatomySectionMode::Split);
            AddDisc();blade({-.57,.063,1.42},{-1,0,0},6.,EAnatomySectionMode::Split);
            AddDisc();blade({0.,-.03,1.19},{0,-1,0},9.,EAnatomySectionMode::Cut);
            AddDisc();blade({.11,0,.38},{0,0,-1},8.,EAnatomySectionMode::Split);
            SetCutGuideVisible(false);break;
        case 7: SelectDisc(1);SetSplitGap(.5f);break;
        case 8: SelectDisc(3);SetSectionMode(EAnatomySectionMode::Off);RemoveDisc();break;
        case 9: SelectDisc(1);SetSplitGap(0.f);break;
        case 10: case 11: case 12: case 13:
            SetAnatomyLanguage(step-10,false);bRefreshPanel=true;break;
        case 14:
            while(Discs.Num()>2){SelectDisc(Discs.Num()-1);RemoveDisc();}
            Pose.SelectedBone=Pose.Rig->Find(TEXT("thigh_l"));SetJointAngle(1,-32.);
            blade({-.095,.005,.62},{0,0,-1},4.,EAnatomySectionMode::Split);
            SetSplitGap(.3f);SetCutGuideVisible(true);break;
        case 15:
            ResetPose();blade({0,0,1.14},{0,-1,0},16.,EAnatomySectionMode::Cut);
            AddDisc();blade({0,0,1.16},{1,0,0},14.,EAnatomySectionMode::Cut);
            SetCutGuideVisible(false);break;
        case 16:
            {
                const auto transform=BodyRoot->GetComponentTransform();
                TArray<FVector> vertices,normals;
                TArray<int32> indices;
                for(const auto& body:BodyParts)for(auto* component:{body.Clipped,body.Cap})
                {
                    if(!component || !component->IsVisible())continue;
                    for(int section=0;section<component->GetNumSections();++section)
                    {
                        const auto* mesh=component->GetProcMeshSection(section);
                        if(!mesh)continue;
                        for(int i=0;i<mesh->ProcIndexBuffer.Num();i+=3)
                        {
                            const FVector a(mesh->ProcVertexBuffer[mesh->ProcIndexBuffer[i]].Position);
                            if(a.Z<100. || a.Z>132. || FMath::Abs(a.X)>16.)continue;
                            for(int edge=0;edge<3;++edge)
                            {
                                const auto& va=mesh->ProcVertexBuffer[mesh->ProcIndexBuffer[i+edge]];
                                const auto& vb=mesh->ProcVertexBuffer[mesh->ProcIndexBuffer[i+(edge+1)%3]];
                                FVector p=FVector(va.Position),q=FVector(vb.Position);
                                FVector n=(FVector(va.Normal)+FVector(vb.Normal)).GetSafeNormal();
                                FVector w=FVector::CrossProduct((q-p).GetSafeNormal(),n)*.07;
                                if(w.IsNearlyZero())continue;
                                p+=.075*n;q+=.075*n;
                                int start=vertices.Num();
                                vertices.Append({p-w,p+w,q+w,q-w});normals.Append({n,n,n,n});
                                indices.Append({start,start+1,start+2,start,start+2,start+3,start+2,start+1,start,start+3,start+2,start});
                            }
                        }
                    }
                }
                wire=AddAnatomyMesh(*BodyRoot);
                wire->CreateMeshSection_LinearColor(0,vertices,indices,normals,{}, {}, {},false,false);
                if(BodyParts.IsValidIndex(Pose.Rig->SkinPart))
                    {
                        auto* tint=UMaterialInstanceDynamic::Create(BodyParts[Pose.Rig->SkinPart].CapMaterial,wire);
                        tint->SetVectorParameterValue(TEXT("Tint"),FLinearColor(.015f,.018f,.022f));
                        wire->SetMaterial(0,tint);
                    }
                wire->SetCastShadow(false);
                Range=125.;LookAt=transform.TransformPosition(FVector(0,0,117));UpdateCamera();
            }
            break;
        case 17:
            if(wire)wire->SetVisibility(false);
            Range=325.;LookAt=BodyRoot->GetComponentTransform().TransformPosition(FVector(0,0,91));UpdateCamera();
            RemoveDisc();blade({0.,-.03,1.19},{0,0,1},55.,EAnatomySectionMode::Split);break;
        case 18:
            blade({2.,0,1.19},{0,0,1},5.,EAnatomySectionMode::Split);break;
        case 19:
            RemoveDisc();blade({4.,0,1.31},{0,0,1},.5,EAnatomySectionMode::Cut);
            SetCutGuideVisible(false);break;
        case 20:
            AddDisc();
            report+=FString::Printf(TEXT("new_disc_radius_cm=%.2f\n"),Discs[SelectedDisc].RadiusCm);
            blade({.11,0,.38},{1,0,0},5.,EAnatomySectionMode::Cut);SetCutGuideVisible(false);break;
        case 21:
            SelectDisc(0);SetSectionMode(EAnatomySectionMode::Split);SetSplitGap(.3f);break;
        case 22:
            SelectDisc(1);RemoveDisc();break;
        case 23:
            SetSectionMode(EAnatomySectionMode::Cut);SetLayer(TEXT("breast_fat"),false);break;
        case 24:
            SetLayer(TEXT("breast_fat"),true);SetLayer(TEXT("breast_gland"),false);break;
        }
        since=FPlatformTime::Seconds();phase=1;return;
    }
    if(phase==1)
    {
        if(bCutRunning || IsPoseChanging() || (HasActiveDiscs() && LastSettled!=Revision) || FPlatformTime::Seconds()-since<1.)return;
        report+=FString::Printf(TEXT("%s\t%d\t%d\t"),names[step],Discs.Num(),bPuppetMode?1:0);
        for(int i=0;i<Discs.Num();++i)
        {
            const auto& d=Discs[i];
            report+=FString::Printf(TEXT("[%.4f %.4f %.4f r%.2f g%.2f outlines%d partial%d] "),d.Pivot.X,d.Pivot.Y,d.Pivot.Z,d.RadiusCm,d.GapCm,
                DiscFeedback.IsValidIndex(i)?DiscFeedback[i].Outlines.Num():0,
                DiscFeedback.IsValidIndex(i) && DiscFeedback[i].bPartial?1:0);
        }
        if(step>=19)
        {
            const auto maxHeight=[](UProceduralMeshComponent* mesh) {
                double maxZ=-1.;
                if(mesh && mesh->IsVisible())for(int i=0;i<mesh->GetNumSections();++i)
                    if(const auto* section=mesh->GetProcMeshSection(i))
                        for(const auto& v:section->ProcVertexBuffer)maxZ=FMath::Max(maxZ, double(v.Position.Z)+mesh->GetRelativeLocation().Z);
                return maxZ;
            };
            const auto& skin=BodyParts[Pose.Rig->SkinPart];
            report+=FString::Printf(TEXT(" main_unlimited=%d composed=%d skin_top_cm=%.3f"),Discs[0].bUnlimited,bFiniteDisplayed,
                FMath::Max(maxHeight(skin.Clipped),maxHeight(skin.SplitPhysical)));
            for(int i=0;i<Data.Parts.Num();++i)
            {
                const auto& part=Data.Parts[i];
                if(part.Layer==TEXT("breast_fat") || part.Layer==TEXT("breast_gland"))
                    report+=FString::Printf(TEXT(" %s_cap=%d"),*part.Layer,maxHeight(BodyParts[i].Cap)>0.);
            }
        }
        report+=TEXT("\n");
        image=FPaths::Combine(dir,FString::Printf(TEXT("%02d-%s.png"),step,names[step]));
        FScreenshotRequest::RequestScreenshot(image,step>=10 && step<=13,false,false,FIntRect(),true);
        phase=2;return;
    }
    if(FScreenshotRequest::IsScreenshotRequested() || IFileManager::Get().FileSize(*image)<=0)return;
    FFileHelper::SaveStringToFile(report,*FPaths::Combine(dir,TEXT("measurements.tsv")),FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
    phase=0;
    if(++step==UE_ARRAY_COUNT(names))
    {
        if(FParse::Param(FCommandLine::Get(),TEXT("AnatomyDiscSavePrefs")))
        {
            SetApproxFill(false);
            SetAnatomyLanguage(2,true);
        }
        FPlatformMisc::RequestExit(false);
    }
}
