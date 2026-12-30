#include "Modules/ModuleManager.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonSerializer.h"
#include "WaterZoneActor.h"

bool HadoExportRuntimeInstances(UWorld* World, const FString& Output);
void HadoExportRuntimeCameras(UWorld* World, const FString& Output);

// Read-only evaluator instrumentation. An empty environment variable is the
// normal path. No water texture, material, actor or controller state is changed.
class FHadoPilotModule : public FDefaultGameModuleImpl
{
    FDelegateHandle TickHandle;
    FString Output;
    FString InstanceOutput;
    double StartSeconds = 0;
    bool Exported = false;
    bool InstanceExportAttempted = false;

    void ExportWaterInfo(UWorld* World, ELevelTick TickType, float DeltaSeconds)
    {
        if (!InstanceOutput.IsEmpty() && World && World->IsGameWorld())
            HadoExportRuntimeCameras(World, InstanceOutput);
        if (!InstanceExportAttempted && !InstanceOutput.IsEmpty() && World &&
            World->IsGameWorld() && FPlatformTime::Seconds() - StartSeconds >= 8.0)
        {
            InstanceExportAttempted = true;
            const bool Saved = HadoExportRuntimeInstances(World, InstanceOutput);
            UE_LOG(LogTemp, Display, TEXT("HADO006 READ_ONLY_INSTANCE_EXPORT saved=%d"), Saved);
        }
        if (Exported || Output.IsEmpty() || !World || !World->IsGameWorld() ||
            FPlatformTime::Seconds() - StartSeconds < 8.0) return;
        for (TActorIterator<AWaterZone> It(World); It; ++It)
        {
            UTextureRenderTarget2D* Texture = It->WaterInfoTexture;
            if (!Texture || Texture->GetFormat() != PF_FloatRGBA) continue;
            TArray<FFloat16Color> Pixels;
            if (!Texture->GameThread_GetRenderTargetResource()->ReadFloat16Pixels(Pixels)) continue;
            if (Pixels.Num() != Texture->SizeX * Texture->SizeY) continue;
            IFileManager::Get().MakeDirectory(*Output, true);
            const FString Binary = FPaths::Combine(Output, TEXT("water_info_rgba16f.bin"));
            const TArrayView<const uint8> Bytes(reinterpret_cast<const uint8*>(Pixels.GetData()), Pixels.Num() * sizeof(FFloat16Color));
            if (!FFileHelper::SaveArrayToFile(Bytes, *Binary)) continue;
            TSharedRef<FJsonObject> Meta = MakeShared<FJsonObject>();
            Meta->SetStringField(TEXT("scope"), TEXT("Read-only native runtime WaterInfo render target; evaluator only"));
            Meta->SetStringField(TEXT("format"), TEXT("little-endian RGBA float16; R/G flow, B normalized water Z, A normalized ground Z"));
            Meta->SetStringField(TEXT("zone"), It->GetName());
            Meta->SetNumberField(TEXT("width"), Texture->SizeX);
            Meta->SetNumberField(TEXT("height"), Texture->SizeY);
            const FVector Center = It->GetTessellatedWaterMeshCenter();
            const FVector Extent = It->GetTessellatedWaterMeshExtent();
            Meta->SetNumberField(TEXT("center_north_cm"), Center.X);
            Meta->SetNumberField(TEXT("center_east_cm"), Center.Y);
            Meta->SetNumberField(TEXT("full_extent_north_cm"), Extent.X);
            Meta->SetNumberField(TEXT("full_extent_east_cm"), Extent.Y);
            Meta->SetNumberField(TEXT("water_z_min_cm"), It->GetWaterHeightExtents().X);
            Meta->SetNumberField(TEXT("water_z_max_cm"), It->GetWaterHeightExtents().Y);
            Meta->SetNumberField(TEXT("ground_z_min_cm"), It->GetGroundZMin());
            Meta->SetNumberField(TEXT("wall_seconds_since_module_start"), FPlatformTime::Seconds() - StartSeconds);
            FString Json;
            FJsonSerializer::Serialize(Meta, TJsonWriterFactory<>::Create(&Json));
            Exported = FFileHelper::SaveStringToFile(Json, *FPaths::Combine(Output, TEXT("water_info_metadata.json")));
            UE_LOG(LogTemp, Display, TEXT("HADO006 READ_ONLY_WATER_INFO_EXPORTED pixels=%d success=%d"), Pixels.Num(), Exported);
            return;
        }
    }

public:
    virtual void StartupModule() override
    {
        Output = FPlatformMisc::GetEnvironmentVariable(TEXT("HADO_WATER_INFO_OUTPUT"));
        InstanceOutput = FPlatformMisc::GetEnvironmentVariable(TEXT("HADO_INSTANCE_OUTPUT"));
        StartSeconds = FPlatformTime::Seconds();
        if (!Output.IsEmpty() || !InstanceOutput.IsEmpty()) TickHandle = FWorldDelegates::OnWorldPostActorTick.AddRaw(this, &FHadoPilotModule::ExportWaterInfo);
    }
    virtual void ShutdownModule() override
    {
        if (TickHandle.IsValid()) FWorldDelegates::OnWorldPostActorTick.Remove(TickHandle);
    }
};

IMPLEMENT_PRIMARY_GAME_MODULE(FHadoPilotModule, HadoRiverPilot006, "HadoRiverPilot006");
