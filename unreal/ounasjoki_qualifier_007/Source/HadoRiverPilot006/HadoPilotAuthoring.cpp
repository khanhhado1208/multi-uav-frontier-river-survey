#include "HadoPilotAuthoring.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Landscape.h"
#include "LandscapeInfo.h"
#include "Misc/FileHelper.h"
#include "WaterBodyRiverActor.h"
#include "WaterBodyComponent.h"
#include "WaterSplineComponent.h"
#include "WaterSplineMetadata.h"
#include "WaterZoneActor.h"
#include "InstancedFoliageActor.h"
#include "FoliageType_InstancedStaticMesh.h"
#include "LandscapeComponent.h"
#include "Engine/Texture.h"
#include "Engine/TextureRenderTarget2D.h"
#include "EngineUtils.h"
#include "WaterMeshComponent.h"
#include "PhysicsEngine/BodySetup.h"
#include "Serialization/JsonSerializer.h"
#if WITH_EDITOR
#include "MeshDescription.h"
#include "LandscapeEdit.h"
#endif

int32 UHadoPilotAuthoring::ReplaceLandscapeHeights(ALandscape* Landscape,
    const FString& ExpectedHeightPath, const FString& NewHeightPath)
{
#if WITH_EDITOR
    if (!Landscape || Landscape->CanHaveLayersContent()) return -1;
    ULandscapeInfo* Info = Landscape->GetLandscapeInfo();
    int32 X1, Y1, X2, Y2;
    if (!Info || !Info->GetLandscapeExtent(X1, Y1, X2, Y2)
        || X1 != 0 || Y1 != 0 || X2 != 252 || Y2 != 252) return -1;
    TArray<uint8> ExpectedBytes, NewBytes;
    const int32 Count = 253 * 253;
    if (!FFileHelper::LoadFileToArray(ExpectedBytes, *ExpectedHeightPath)
        || !FFileHelper::LoadFileToArray(NewBytes, *NewHeightPath)
        || ExpectedBytes.Num() != Count * 2 || NewBytes.Num() != Count * 2) return -1;
    TArray<uint16> Current, New;
    Current.SetNumZeroed(Count);
    New.SetNumUninitialized(Count);
    int32 Changed = 0;
    {
        FHeightmapAccessor<false> Access(Info);
        Access.GetDataFast(X1, Y1, X2, Y2, Current.GetData());
        for (int32 I = 0; I < Count; ++I)
        {
            const uint16 Expected = uint16(ExpectedBytes[2*I])
                | (uint16(ExpectedBytes[2*I+1]) << 8);
            if (Current[I] != Expected) return -1;
            New[I] = uint16(NewBytes[2*I]) | (uint16(NewBytes[2*I+1]) << 8);
            Changed += Current[I] != New[I];
        }
        Landscape->Modify();
        Access.SetData(X1, Y1, X2, Y2, New.GetData());
        Access.Flush();
        Access.GetDataFast(X1, Y1, X2, Y2, Current.GetData());
        if (Current != New) return -1;
    } // Native accessor updates bounds and recreates changed collision here.
    PinLandscapeResidency(Landscape);
    Landscape->MarkPackageDirty();
    return Changed;
#else
    return -1;
#endif
}

ALandscape* UHadoPilotAuthoring::ImportLandscape(UObject* WorldContext,
    const FString& HeightPath, int32 Size, float GridCm, UMaterialInterface* Material)
{
#if WITH_EDITOR
    UWorld* World = GEngine->GetWorldFromContextObjectChecked(WorldContext);
    TArray<uint8> Bytes;
    if ((Size < 64 || Size > 1513 || (Size - 1) % 63 != 0) || GridCm != 200.f || !FFileHelper::LoadFileToArray(Bytes, *HeightPath)
        || Bytes.Num() != Size * Size * 2)
    {
        UE_LOG(LogTemp, Error, TEXT("HADO006: expected square (63k+1) uint16 heights at 2 m spacing"));
        return nullptr;
    }
    TArray<uint16> Heights;
    Heights.SetNumUninitialized(Size * Size);
    for (int32 I = 0; I < Heights.Num(); ++I)
        Heights[I] = uint16(Bytes[2*I]) | (uint16(Bytes[2*I+1]) << 8);
    ALandscape* Land = World->SpawnActor<ALandscape>();
    const float HalfExtent = (Size - 1) * GridCm / 2;
    Land->SetActorLocation(FVector(-HalfExtent, -HalfExtent, 0));
    Land->SetActorScale3D(FVector(GridCm, GridCm, 100));
    Land->LandscapeMaterial = Material;
    TMap<FGuid, TArray<uint16>> HeightLayers;
    HeightLayers.Add(FGuid(), MoveTemp(Heights));
    TMap<FGuid, TArray<FLandscapeImportLayerInfo>> PaintLayers;
    PaintLayers.Add(FGuid(), TArray<FLandscapeImportLayerInfo>());
    Land->Import(FGuid::NewGuid(), 0, 0, Size-1, Size-1, 1, 63,
        HeightLayers, *HeightPath, PaintLayers, ELandscapeImportAlphamapType::Additive);
    Land->CreateLandscapeInfo();
    Land->RegisterAllComponents();
    // Label changes invoke PostEditChangeProperty, which requires Import's GUID.
    Land->SetActorLabel(TEXT("Ounasjoki_DEM2m_ModeledBed_006"));
    Land->PostEditChange();
    return Land;
#else
    return nullptr;
#endif
}

FString UHadoPilotAuthoring::ExportWaterInfoMesh(UObject* WorldContext)
{
#if WITH_EDITOR
    UWorld* World = GEngine->GetWorldFromContextObjectChecked(WorldContext);
    TSharedRef<FJsonObject> Report = MakeShared<FJsonObject>();
    TArray<TSharedPtr<FJsonValue>> Bodies;
    for (TActorIterator<AWaterBodyRiver> It(World); It; ++It)
    {
        UWaterBodyComponent* Body = It->GetWaterBodyComponent();
        // Public UE API copies the same WaterBodyMeshVertices/Indices buffers
        // used by WaterInfo. No HLOD simplification occurs without an override.
        if (Body->GetWaterMeshOverride()) return TEXT("{}");
        const FMeshDescription Mesh = Body->GetHLODMeshDescription();
        if (Mesh.Vertices().Num() == 0) return TEXT("{}");
        TSharedRef<FJsonObject> Row = MakeShared<FJsonObject>();
        TArray<TSharedPtr<FJsonValue>> Vertices, Triangles;
        TMap<FVertexID, int32> Indices;
        for (FVertexID Id : Mesh.Vertices().GetElementIDs())
        {
            const FVector P = Body->GetComponentTransform().TransformPosition(FVector(Mesh.GetVertexPosition(Id)));
            Indices.Add(Id, Vertices.Num());
            TArray<TSharedPtr<FJsonValue>> XYZ;
            XYZ.Add(MakeShared<FJsonValueNumber>(P.X));
            XYZ.Add(MakeShared<FJsonValueNumber>(P.Y));
            XYZ.Add(MakeShared<FJsonValueNumber>(P.Z));
            Vertices.Add(MakeShared<FJsonValueArray>(XYZ));
        }
        for (FTriangleID Id : Mesh.Triangles().GetElementIDs())
        {
            const TArrayView<const FVertexID> T = Mesh.GetTriangleVertices(Id);
            TArray<TSharedPtr<FJsonValue>> ABC;
            ABC.Add(MakeShared<FJsonValueNumber>(Indices[T[0]]));
            ABC.Add(MakeShared<FJsonValueNumber>(Indices[T[1]]));
            ABC.Add(MakeShared<FJsonValueNumber>(Indices[T[2]]));
            Triangles.Add(MakeShared<FJsonValueArray>(ABC));
        }
        Row->SetStringField(TEXT("actor"), It->GetName());
        Row->SetArrayField(TEXT("vertices_world_neu_cm"), Vertices);
        Row->SetArrayField(TEXT("triangles"), Triangles);
        Bodies.Add(MakeShared<FJsonValueObject>(Row));
    }
    Report->SetArrayField(TEXT("bodies"), Bodies);
    Report->SetStringField(TEXT("scope"), TEXT("Native WaterInfo input mesh, not sensor depth or source GIS polygon"));
    FString Result;
    FJsonSerializer::Serialize(Report, TJsonWriterFactory<>::Create(&Result));
    return Result;
#else
    return TEXT("{}");
#endif
}

AWaterBodyRiver* UHadoPilotAuthoring::CreateRiver(UObject* WorldContext,
    const TArray<FVector>& Points, const TArray<float>& WidthsCm)
{
#if WITH_EDITOR
    if (Points.Num() < 2 || Points.Num() != WidthsCm.Num()) return nullptr;
    UWorld* World = GEngine->GetWorldFromContextObjectChecked(WorldContext);
    AWaterBodyRiver* River = World->SpawnActor<AWaterBodyRiver>();
    River->SetActorLabel(TEXT("Ounasjoki_SYKE_WaterBodyRiver_006"));
    UWaterBodyComponent* Body = River->GetWaterBodyComponent();
    // Preserve the recorded imported DEM/bed model. Do not let an implicit water
    // brush edit the banks or introduce an unrecorded bathymetry model.
    Body->bAffectsLandscape = false;
    UWaterSplineComponent* Spline = River->GetWaterSpline();
    Spline->SetClosedLoop(false, false);
    Spline->SetSplinePoints(Points, ESplineCoordinateSpace::World, false);
    UWaterSplineMetadata* Meta = River->GetWaterSplineMetadata();
    Meta->Reset(Points.Num());
    for (int32 I = 0; I < Points.Num(); ++I)
    {
        // Piecewise-linear sections preserve the sampled source cross-sections.
        Spline->SetSplinePointType(I, ESplinePointType::Linear, false);
        Meta->RiverWidth.AddPoint(I, WidthsCm[I]);
        Meta->Depth.AddPoint(I, 150.f); // declared nominal 1.5 m bed model
        Meta->WaterVelocityScalar.AddPoint(I, 0.f); // flow direction not GIS-qualified
        Meta->AudioIntensity.AddPoint(I, 0.f);
    }
    Spline->UpdateSpline();
    Body->SetWaterMaterial(LoadObject<UMaterialInterface>(nullptr,
        TEXT("/Water/Materials/WaterSurface/Water_Material_River.Water_Material_River")));
    FOnWaterBodyChangedParams Params;
    Params.bShapeOrPositionChanged = true;
    Params.bWeightmapSettingsChanged = true;
    Body->OnWaterBodyChanged(Params);
    River->PostEditChange();
    return River;
#else
    return nullptr;
#endif
}

AWaterZone* UHadoPilotAuthoring::CreateWaterZone(UObject* WorldContext, float ExtentCm)
{
#if WITH_EDITOR
    UWorld* World = GEngine->GetWorldFromContextObjectChecked(WorldContext);
    AWaterZone* Zone = World->SpawnActor<AWaterZone>();
    Zone->SetZoneExtent(FVector2D(ExtentCm, ExtentCm));
    Zone->SetRenderTargetResolution(FIntPoint(512, 512));
    Zone->PostEditChange();
    return Zone;
#else
    return nullptr;
#endif
}

int32 UHadoPilotAuthoring::AddFoliage(UObject* WorldContext, UStaticMesh* Mesh,
    const TArray<FTransform>& Transforms)
{
#if WITH_EDITOR
    if (!Mesh) return 0;
    UWorld* World = GEngine->GetWorldFromContextObjectChecked(WorldContext);
    AInstancedFoliageActor* Owner =
        AInstancedFoliageActor::GetInstancedFoliageActorForCurrentLevel(World, true);
    UFoliageType_InstancedStaticMesh* Type =
        NewObject<UFoliageType_InstancedStaticMesh>(Owner, NAME_None, RF_Transactional);
    Type->SetStaticMesh(Mesh);
    Type->CullDistance = FInt32Interval(0, 80000);
    Type->bEnableDensityScaling = false;
    Type->BodyInstance.SetCollisionProfileName(TEXT("BlockAll"));
    // The Blueprint convenience AddInstances lacks FOLIAGE_API in UE 5.2.
    // Use the exported editor API; this pilot has one non-partitioned level.
    FFoliageInfo* Info = nullptr;
    UFoliageType* RegisteredType = Owner->AddFoliageType(Type, &Info);
    if (!RegisteredType || !Info) return 0;
    TArray<FFoliageInstance> Instances;
    Instances.Reserve(Transforms.Num());
    TArray<const FFoliageInstance*> InstancePointers;
    for (const FTransform& Transform : Transforms)
    {
        FFoliageInstance& Instance = Instances.AddDefaulted_GetRef();
        Instance.Location = Transform.GetLocation();
        Instance.Rotation = Transform.Rotator();
        Instance.DrawScale3D = FVector3f(Transform.GetScale3D());
        InstancePointers.Add(&Instance);
    }
    Info->AddInstances(RegisteredType, InstancePointers);
    Owner->MarkPackageDirty();
    return Transforms.Num();
#else
    return 0;
#endif
}

#if WITH_EDITOR
#include "AssetCompilingManager.h"
#endif

void UHadoPilotAuthoring::FinishAssetCompilation()
{
#if WITH_EDITOR
    FAssetCompilingManager::Get().FinishAllCompilation();
#endif
}

int32 UHadoPilotAuthoring::PinLandscapeResidency(ALandscape* Landscape)
{
#if WITH_EDITOR
    if (!Landscape) return 0;
    TSet<UTexture*> Textures;
    Landscape->MaxLODLevel = 0;
    for (ULandscapeComponent* Component : Landscape->LandscapeComponents)
    {
        Component->SetForcedLOD(0);
        for (UTexture* Texture : Component->GetGeneratedTextures())
            if (Texture) Textures.Add(Texture);
    }
    for (UTexture* Texture : Textures)
    {
        Texture->NeverStream = true;
        Texture->PostEditChange();
        Texture->MarkPackageDirty();
    }
    Landscape->MarkPackageDirty();
    return Textures.Num();
#else
    return 0;
#endif
}

FString UHadoPilotAuthoring::InspectWater(UObject* WorldContext)
{
    UWorld* World = GEngine->GetWorldFromContextObjectChecked(WorldContext);
    TSharedRef<FJsonObject> Report = MakeShared<FJsonObject>();
    TArray<TSharedPtr<FJsonValue>> Zones, Bodies;
    for (TActorIterator<AWaterZone> It(World); It; ++It)
    {
        It->Update();
        TSharedRef<FJsonObject> Row = MakeShared<FJsonObject>();
        Row->SetStringField(TEXT("name"), It->GetName());
        auto* Mesh = It->GetWaterMeshComponent();
        Mesh->Update();
        Row->SetNumberField(TEXT("quadtree_nodes"), Mesh->GetWaterQuadTree().GetNodeCount());
        Row->SetNumberField(TEXT("quadtree_materials"), Mesh->GetWaterQuadTree().GetWaterMaterials().Num());
        Row->SetBoolField(TEXT("water_info_texture_present"), It->WaterInfoTexture != nullptr);
        Zones.Add(MakeShared<FJsonValueObject>(Row));
    }
    for (TActorIterator<AWaterBodyRiver> It(World); It; ++It)
    {
        auto* Body = It->GetWaterBodyComponent();
        TSharedRef<FJsonObject> Row = MakeShared<FJsonObject>();
        Row->SetStringField(TEXT("name"), It->GetName());
        Row->SetBoolField(TEXT("generates_tiles"), Body->ShouldGenerateWaterMeshTile());
        TArray<UPrimitiveComponent*> Components = Body->GetCollisionComponents(false);
        int32 ConvexCount = 0;
        for (auto* Component : Components)
            if (Component && Component->GetBodySetup())
                ConvexCount += Component->GetBodySetup()->AggGeom.ConvexElems.Num();
        Row->SetNumberField(TEXT("collision_components"), Components.Num());
        Row->SetNumberField(TEXT("collision_convex_elements"), ConvexCount);
        Bodies.Add(MakeShared<FJsonValueObject>(Row));
    }
    Report->SetArrayField(TEXT("zones"), Zones);
    Report->SetArrayField(TEXT("bodies"), Bodies);
    FString Result;
    FJsonSerializer::Serialize(Report, TJsonWriterFactory<>::Create(&Result));
    return Result;
}
