#include "HadoPilotAuthoring.h"
#if WITH_EDITOR
#include "Components/InstancedStaticMeshComponent.h"
#include "DataDrivenShaderPlatformInfo.h"
#include "RHI.h"
#include "Engine/Engine.h"
#include "Engine/InstancedStaticMesh.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RenderingThread.h"
#include "Serialization/JsonSerializer.h"
#include "StaticMeshResources.h"

namespace {
TSharedPtr<FJsonValue> MatrixJSON(const FMatrix& Matrix)
{
    TArray<TSharedPtr<FJsonValue>> Rows;
    for (int32 I = 0; I < 4; ++I)
    {
        TArray<TSharedPtr<FJsonValue>> Values;
        for (int32 J = 0; J < 4; ++J)
            Values.Add(MakeShared<FJsonValueNumber>(Matrix.M[I][J]));
        Rows.Add(MakeShared<FJsonValueArray>(Values));
    }
    return MakeShared<FJsonValueArray>(Rows);
}
}
#endif

bool UHadoPilotAuthoring::ExportInstancedRenderGeometry(UObject* WorldContext,
    const FString& OutputDirectory)
{
#if WITH_EDITOR
    UWorld* World = GEngine->GetWorldFromContextObjectChecked(WorldContext);
    FinishAssetCompilation();
    FlushRenderingCommands();
    TArray<TSharedPtr<FJsonValue>> Meshes, Components;
    TMap<UStaticMesh*, int32> MeshIds;
    for (TActorIterator<AActor> Actor(World); Actor; ++Actor)
    {
        TArray<UInstancedStaticMeshComponent*> Instances;
        Actor->GetComponents(Instances);
        for (UInstancedStaticMeshComponent* Component : Instances)
        {
            UStaticMesh* Mesh = Component->GetStaticMesh();
            if (!Mesh || Component->GetInstanceCount() == 0) continue;
            if (Component->GetInstanceCount() > 40000 || !Mesh->GetRenderData()
                || !Component->PerInstanceRenderData) return false;
            if (!MeshIds.Contains(Mesh))
            {
                const int32 Id = MeshIds.Num();
                MeshIds.Add(Mesh, Id);
                const FStaticMeshLODResources& LOD = Mesh->GetRenderData()->LODResources[0];
                const uint32 VertexCount = LOD.VertexBuffers.PositionVertexBuffer.GetNumVertices();
                const FIndexArrayView Indices = LOD.IndexBuffer.GetArrayView();
                if (VertexCount == 0 || Indices.Num() == 0 || Indices.Num() > 3000000) return false;
                TArray<float> Vertices;
                Vertices.Reserve(VertexCount * 5);
                for (uint32 I = 0; I < VertexCount; ++I)
                {
                    const FVector3f P = LOD.VertexBuffers.PositionVertexBuffer.VertexPosition(I);
                    const FVector2f UV = LOD.VertexBuffers.StaticMeshVertexBuffer.GetVertexUV(I, 0);
                    Vertices.Append({P.X, P.Y, P.Z, UV.X, UV.Y});
                }
                TArray<uint32> Faces;
                Faces.Reserve(Indices.Num());
                for (int32 I = 0; I < Indices.Num(); ++I) Faces.Add(Indices[I]);
                const FString VertexName = FString::Printf(TEXT("mesh%d_vertices_f32.bin"), Id);
                const FString FaceName = FString::Printf(TEXT("mesh%d_indices_u32.bin"), Id);
                TArray<uint8> Bytes;
                Bytes.Append(reinterpret_cast<const uint8*>(Vertices.GetData()), Vertices.Num() * sizeof(float));
                if (!FFileHelper::SaveArrayToFile(Bytes, *FPaths::Combine(OutputDirectory, VertexName))) return false;
                Bytes.Reset();
                Bytes.Append(reinterpret_cast<const uint8*>(Faces.GetData()), Faces.Num() * sizeof(uint32));
                if (!FFileHelper::SaveArrayToFile(Bytes, *FPaths::Combine(OutputDirectory, FaceName))) return false;
                TSharedRef<FJsonObject> Row = MakeShared<FJsonObject>();
                Row->SetNumberField(TEXT("id"), Id);
                Row->SetStringField(TEXT("mesh"), Mesh->GetPathName());
                Row->SetNumberField(TEXT("vertices"), VertexCount);
                Row->SetNumberField(TEXT("triangles"), Faces.Num() / 3);
                Row->SetStringField(TEXT("vertex_file"), VertexName);
                Row->SetStringField(TEXT("index_file"), FaceName);
                TArray<TSharedPtr<FJsonValue>> Sections;
                for (const FStaticMeshSection& Section : LOD.Sections)
                {
                    TSharedRef<FJsonObject> S = MakeShared<FJsonObject>();
                    S->SetNumberField(TEXT("first_index"), Section.FirstIndex);
                    S->SetNumberField(TEXT("triangles"), Section.NumTriangles);
                    S->SetNumberField(TEXT("material_index"), Section.MaterialIndex);
                    Sections.Add(MakeShared<FJsonValueObject>(S));
                }
                Row->SetArrayField(TEXT("sections"), Sections);
                Meshes.Add(MakeShared<FJsonValueObject>(Row));
            }
            const FStaticMeshInstanceBuffer& Buffer = Component->PerInstanceRenderData->InstanceBuffer;
            if (!Buffer.GetInstanceData() || Buffer.GetNumInstances() != uint32(Component->GetInstanceCount())) return false;
            TSharedRef<FJsonObject> Row = MakeShared<FJsonObject>();
            Row->SetStringField(TEXT("component"), Component->GetPathName());
            Row->SetNumberField(TEXT("mesh_id"), MeshIds[Mesh]);
            Row->SetBoolField(TEXT("half_precision_instance_linear_transform"), Buffer.GetInstanceData()->GetTranslationUsesHalfs());
            TArray<TSharedPtr<FJsonValue>> Materials, Transforms;
            for (int32 I = 0; I < Component->GetNumMaterials(); ++I)
            {
                UMaterialInterface* Material = Component->GetMaterial(I);
                TSharedRef<FJsonObject> M = MakeShared<FJsonObject>();
                M->SetStringField(TEXT("path"), Material ? Material->GetPathName() : TEXT("NONE"));
                M->SetNumberField(TEXT("blend_mode"), Material ? int32(Material->GetBlendMode()) : -1);
                Materials.Add(MakeShared<FJsonValueObject>(M));
            }
            for (int32 I = 0; I < Component->GetInstanceCount(); ++I)
            {
                const int32 RenderIndex = Component->GetRenderIndex(I);
                if (RenderIndex < 0 || RenderIndex >= int32(Buffer.GetNumInstances())) return false;
                FRenderTransform Render;
                Buffer.GetInstanceTransform(RenderIndex, Render);
                FMatrix Local = FMatrix::Identity;
                for (int32 R = 0; R < 3; ++R)
                    for (int32 C = 0; C < 3; ++C) Local.M[R][C] = Render.TransformRows[R][C];
                Local.M[3][0] = Render.Origin.X;
                Local.M[3][1] = Render.Origin.Y;
                Local.M[3][2] = Render.Origin.Z;
                FTransform CPU;
                if (!Component->GetInstanceTransform(I, CPU, true)) return false;
                TSharedRef<FJsonObject> T = MakeShared<FJsonObject>();
                T->SetNumberField(TEXT("instance_index"), I);
                T->SetNumberField(TEXT("render_index"), RenderIndex);
                T->SetField(TEXT("render_world_matrix"), MatrixJSON(Local * Component->GetRenderMatrix()));
                // Follow InstanceSceneShaderData::Build: compose in render-float
                // precision, remove shear, then native compressed-transform
                // encode/decode. Pilot NEU cm coordinates occupy LWC tile zero.
                const FMatrix PrimitiveMatrix = Component->GetRenderMatrix();
                if (PrimitiveMatrix.GetOrigin().GetAbsMax() > 50000.0) return false;
                FRenderTransform GPUTransform = Render * FRenderTransform(PrimitiveMatrix);
                GPUTransform.Orthogonalize();
                const bool Compressed = FDataDrivenShaderPlatformInfo::GetSupportSceneDataCompressedTransforms(GMaxRHIShaderPlatform);
                if (Compressed) GPUTransform = FCompressedTransform(GPUTransform).ToRenderTransform();
                T->SetBoolField(TEXT("gpu_scene_compressed_transform"), Compressed);
                T->SetField(TEXT("gpu_world_matrix"), MatrixJSON(FMatrix(GPUTransform.ToMatrix())));
                T->SetField(TEXT("cpu_world_matrix"), MatrixJSON(CPU.ToMatrixWithScale()));
                Transforms.Add(MakeShared<FJsonValueObject>(T));
            }
            Row->SetArrayField(TEXT("materials"), Materials);
            Row->SetArrayField(TEXT("instances"), Transforms);
            Components.Add(MakeShared<FJsonValueObject>(Row));
        }
    }
    TSharedRef<FJsonObject> Report = MakeShared<FJsonObject>();
    Report->SetStringField(TEXT("scope"), TEXT("Editor LOD0 buffers, native pre-GPUScene transforms and native GPUScene compression roundtrip reconstruction; no sensor depth"));
    Report->SetArrayField(TEXT("meshes"), Meshes);
    Report->SetArrayField(TEXT("components"), Components);
    FString Text;
    FJsonSerializer::Serialize(Report, TJsonWriterFactory<>::Create(&Text));
    return Meshes.Num() > 0 && FFileHelper::SaveStringToFile(Text,
        *FPaths::Combine(OutputDirectory, TEXT("render_geometry.json")));
#else
    return false;
#endif
}
