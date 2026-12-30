#pragma once

#include "CoreMinimal.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "HadoPilotAuthoring.generated.h"

class ALandscape;
class AWaterBodyRiver;
class AWaterZone;
class UMaterialInterface;
class UStaticMesh;

/** Editor authoring only. Native geometry stays outside the HADO controller. */
UCLASS()
class HADORIVERPILOT006_API UHadoPilotAuthoring : public UBlueprintFunctionLibrary
{
    GENERATED_BODY()
public:
    /** Import little-endian uint16 Landscape heights; native NEU centimetres.
     * Data index is East-row * Size + North-column. Z=(value-32768)*100/128 cm.
     * The input is an explicitly recorded terrain/bed model, never sensor depth.
     */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static ALandscape* ImportLandscape(UObject* WorldContext, const FString& HeightPath,
        int32 Size, float GridCm, UMaterialInterface* Material);

    /** Bounded bed sensitivity: verify existing uint16 grid, replace and read back.
     * Same 253x253 NEU layout as ImportLandscape; preserves the actor and assets.
     * Returns changed grid nodes, or -1 on mismatch. Editor-only, no sensor edits.
     */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static int32 ReplaceLandscapeHeights(ALandscape* Landscape,
        const FString& ExpectedHeightPath, const FString& NewHeightPath);

    /** River spline points are native NEU cm; widths are full shore-to-shore cm. */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static AWaterBodyRiver* CreateRiver(UObject* WorldContext,
        const TArray<FVector>& Points, const TArray<float>& WidthsCm);

    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static AWaterZone* CreateWaterZone(UObject* WorldContext, float ExtentCm);

    /** Add real mesh instances through Unreal's foliage system, with fixed transforms. */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static int32 AddFoliage(UObject* WorldContext, UStaticMesh* Mesh,
        const TArray<FTransform>& Transforms);

    /** Keep the small recorded DEM grid resident; no height or camera edit. */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static int32 PinLandscapeResidency(ALandscape* Landscape);

    /** Evaluator-side water mesh/collision diagnostics; not a depth observation. */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static FString InspectWater(UObject* WorldContext);

    /** Complete asset/shader jobs before saving or qualifying rendered assets. */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static void FinishAssetCompilation();

    /** Independent mesh that UE uses to render WaterInfo; native world NEU cm. */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static FString ExportWaterInfoMesh(UObject* WorldContext);

    /** Read-only LOD0 vertex/index and native render-instance buffers.
     * Binary vertices are little-endian float32 XYZ cm + UV0, indices uint32.
     * JSON matrices use UE row vectors: [x,y,z,1] * matrix -> world NEU cm.
     */
    UFUNCTION(BlueprintCallable, Category="HADO Authoring")
    static bool ExportInstancedRenderGeometry(UObject* WorldContext,
        const FString& OutputDirectory);
};
