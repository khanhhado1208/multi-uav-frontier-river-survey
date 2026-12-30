#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/InstancedStaticMesh.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "HAL/FileManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "RenderingThread.h"
#include "Serialization/JsonSerializer.h"

// Evaluator-only readback of the packaged instance buffers. Never enables CPU
// retention, rebuilds clusters, changes transforms, or substitutes physics data.
bool HadoExportRuntimeInstances(UWorld* World, const FString& Output)
{
    FlushRenderingCommands();
    TArray<TSharedPtr<FJsonValue>> Components;
    int32 Missing = 0, Total = 0;
    for (TActorIterator<AActor> Actor(World); Actor; ++Actor)
    {
        TArray<UInstancedStaticMeshComponent*> List;
        Actor->GetComponents(List);
        for (UInstancedStaticMeshComponent* C : List)
        {
            if (!C->GetStaticMesh() || C->GetInstanceCount() == 0) continue;
            TSharedRef<FJsonObject> Row = MakeShared<FJsonObject>();
            Row->SetStringField(TEXT("component"), C->GetPathName());
            Row->SetStringField(TEXT("mesh"), C->GetStaticMesh()->GetPathName());
            Row->SetNumberField(TEXT("instances_expected"), C->GetInstanceCount());
            TArray<TSharedPtr<FJsonValue>> Instances;
            for (int32 I = 0; I < C->GetInstanceCount(); ++I)
            {
                const int32 R = C->GetRenderIndex(I);
                if (!C->PerInstanceRenderData || R < 0)
                { ++Missing; continue; }
                const auto& Buffer = C->PerInstanceRenderData->InstanceBuffer;
                if (!Buffer.GetInstanceData() || !Buffer.GetInstanceData()->IsValidIndex(R))
                { ++Missing; continue; }
                FRenderTransform Transform;
                Buffer.GetInstanceTransform(R, Transform);
                const FMatrix Matrix = FMatrix(Transform.ToMatrix()) * C->GetRenderMatrix();
                TArray<TSharedPtr<FJsonValue>> Rows;
                for (int32 A = 0; A < 4; ++A)
                {
                    TArray<TSharedPtr<FJsonValue>> Values;
                    for (int32 B = 0; B < 4; ++B)
                        Values.Add(MakeShared<FJsonValueNumber>(Matrix.M[A][B]));
                    Rows.Add(MakeShared<FJsonValueArray>(Values));
                }
                TSharedRef<FJsonObject> Item = MakeShared<FJsonObject>();
                Item->SetNumberField(TEXT("instance_index"), I);
                Item->SetNumberField(TEXT("render_index"), R);
                Item->SetArrayField(TEXT("render_world_matrix"), Rows);
                Instances.Add(MakeShared<FJsonValueObject>(Item));
                ++Total;
            }
            Row->SetArrayField(TEXT("instances"), Instances);
            Components.Add(MakeShared<FJsonValueObject>(Row));
        }
    }
    TSharedRef<FJsonObject> Report = MakeShared<FJsonObject>();
    Report->SetStringField(TEXT("status"), Missing == 0 ? TEXT("RUNTIME_BUFFERS_EXPORTED") : TEXT("RUNTIME_BUFFER_CPU_DATA_UNAVAILABLE"));
    Report->SetNumberField(TEXT("missing_instances"), Missing);
    Report->SetNumberField(TEXT("exported_instances"), Total);
    Report->SetArrayField(TEXT("components"), Components);
    FString Text;
    FJsonSerializer::Serialize(Report, TJsonWriterFactory<>::Create(&Text));
    IFileManager::Get().MakeDirectory(*Output, true);
    return FFileHelper::SaveStringToFile(Text, *FPaths::Combine(Output, TEXT("runtime_instances.json")));
}
