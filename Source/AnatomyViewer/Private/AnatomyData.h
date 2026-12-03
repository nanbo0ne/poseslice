#pragma once

#include "CoreMinimal.h"
#include "AnatomyCutCore.h"

struct FAnatomyMaterial
{
    FLinearColor Color = FLinearColor::White;
    float Roughness = 0.5f;
    float Metallic = 0.f;
    float Sss = 0.f;
    FString ColorAsset, NormalAsset, RoughnessAsset, OpacityAsset, SpecularAsset;
};

struct FAnatomyPart
{
    FString Id, Label, Layer, Kind, File, VolumeFile;
    TArray<FString> Materials;
};

struct FAnatomyScene
{
    FString Id, Label, StaticAsset;
    FVector BodyOrigin = FVector::ZeroVector;
    bool bSupine = false;
    FVector CameraPosition = FVector(80., 175., 208.);
    FVector CameraTarget = FVector(0., 0., 86.);
    float CameraFov = 67.f;
    TArray<FAnatomyPart> Parts;
};

struct FAnatomyLayer
{
    FString Id, Label, Exclusive;
    bool bVisible = true;
};

struct FAnatomyData
{
    FString Root;
    TMap<FString, FAnatomyMaterial> Materials;
    TArray<FAnatomyPart> Parts;
    TArray<FAnatomyScene> Scenes;
    TArray<FAnatomyLayer> Layers;

    bool Load(FString& Error);
    bool ReadMesh(const FString& File, anatomy_cut::Mesh& Mesh, FString& Error) const;
};

inline FVector ToUnrealPoint(const anatomy_cut::Vec3& Point)
{
    return FVector(Point.x * 100., -Point.y * 100., Point.z * 100.);
}

inline FVector ToUnrealVector(const anatomy_cut::Vec3& Vector)
{
    return FVector(Vector.x, -Vector.y, Vector.z);
}
