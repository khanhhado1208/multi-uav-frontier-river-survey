#include "Components/SceneCaptureComponent2D.h"
#include "Engine/TextureRenderTarget2D.h"
#include "EngineUtils.h"
#include "HAL/FileManager.h"
#include "Math/PerspectiveMatrix.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonSerializer.h"

// Default-off evaluator observation of native component transforms and the
// projection construction in UE5.2 SceneCaptureRendering.cpp. Never alters the
// camera or float publication payload. Repeated identical states are omitted.
void HadoExportRuntimeCameras(UWorld* World, const FString& Output)
{
    static TSet<FString> Seen;
    for (TActorIterator<AActor> Actor(World); Actor; ++Actor)
    {
        TArray<USceneCaptureComponent2D*> Captures;
        Actor->GetComponents(Captures);
        for (USceneCaptureComponent2D* C : Captures)
        {
            UTextureRenderTarget2D* Texture = C->TextureTarget;
            if (!Texture || Texture->SizeX != 640 || Texture->SizeY != 360) continue;
            FTransform Transform = C->GetComponentToWorld();
            const FVector Origin = Transform.GetTranslation();
            Transform.SetTranslation(FVector::ZeroVector);
            Transform.SetScale3D(FVector::OneVector);
            const FMatrix Rotation = Transform.ToInverseMatrixWithScale() * FMatrix(
                FPlane(0,0,1,0), FPlane(1,0,0,0), FPlane(0,1,0,0), FPlane(0,0,0,1));
            const float FOV = C->FOVAngle * (float)PI / 360.0f;
            const float Aspect = Texture->SizeX / float(Texture->SizeY);
            const float Near = C->bOverride_CustomNearClippingPlane ? C->CustomNearClippingPlane : GNearClippingPlane;
            const FMatrix Projection = C->bUseCustomProjectionMatrix ? C->CustomProjectionMatrix : FReversedZPerspectiveMatrix(FOV,FOV,1.0f,Aspect,Near,Near);
            TSharedRef<FJsonObject> Row = MakeShared<FJsonObject>();
            Row->SetStringField(TEXT("component"), C->GetPathName());
            Row->SetNumberField(TEXT("width"), Texture->SizeX);
            Row->SetNumberField(TEXT("height"), Texture->SizeY);
            Row->SetNumberField(TEXT("native_fov_degrees"), C->FOVAngle);
            Row->SetBoolField(TEXT("custom_projection"), C->bUseCustomProjectionMatrix);
            TArray<TSharedPtr<FJsonValue>> Position;
            for (int32 I=0; I<3; ++I) Position.Add(MakeShared<FJsonValueNumber>(Origin[I]));
            Row->SetArrayField(TEXT("origin_neu_cm"), Position);
            for (int32 Kind=0; Kind<2; ++Kind)
            {
                const FMatrix& Matrix = Kind == 0 ? Rotation : Projection;
                TArray<TSharedPtr<FJsonValue>> Rows;
                for (int32 I=0; I<4; ++I)
                {
                    TArray<TSharedPtr<FJsonValue>> Values;
                    for (int32 J=0; J<4; ++J) Values.Add(MakeShared<FJsonValueNumber>(Matrix.M[I][J]));
                    Rows.Add(MakeShared<FJsonValueArray>(Values));
                }
                Row->SetArrayField(Kind == 0 ? TEXT("native_view_rotation") : TEXT("native_projection"), Rows);
            }
            FString Text;
            FJsonSerializer::Serialize(Row, TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Text));
            if (Seen.Contains(Text)) continue;
            Seen.Add(Text);
            IFileManager::Get().MakeDirectory(*Output, true);
            FFileHelper::SaveStringToFile(Text + TEXT("\n"), *FPaths::Combine(Output,TEXT("native_cameras.jsonl")),
                FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(), FILEWRITE_Append);
        }
    }
}
