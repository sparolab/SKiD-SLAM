#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "MareFilm.generated.h"

class USceneCaptureComponent2D;

/**
 * Cameras that follow the robots, one picture per view and frame. A frame of MARE is 1/30 s of simulation time however long it takes
 * to draw, so the pictures make a film at 30 frames per simulated second. Folder/<view>/<frame>.jpg and Folder/frames.csv (frame,
 * simulation time [s], and per view the camera's x, y, z [m, Unreal's axes], yaw, pitch [deg]). Spawned by unreal/spawn_humanoids.py.
 */
UCLASS(meta = (DisplayName = "MARE Film"))
class MAREHUMANOID_API AMareFilm : public AActor
{
	GENERATED_BODY()

public:
	AMareFilm();

	/** The components followed (robots' pelvis or base_link), by name; Targets[i] of Actors[i]. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Film")
	TArray<TObjectPtr<AActor>> Actors;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Film")
	TArray<FString> Targets;

	/** One view per entry, angles in degrees, distances in metres:
	 *  "NAME follow INDEX DISTANCE ANGLE UP FOV": Actors[INDEX] from ANGLE off its front (0 front, 90 side, 180 behind), on the side the
	 *    sun shines on, UP above it; the camera goes round it slowly when that side changes, and higher when a rock is in between.
	 *  "NAME wide INDEX,INDEX DISTANCE ANGLE DOWN FOV": the first of these Actors, and the others of them while they are near it, from
	 *    ANGLE beside the sun, DOWN steep. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Film")
	TArray<FString> Views;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Film")
	FString Folder;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Film")
	int32 Width = 1920;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Film")
	int32 Height = 1080;

	/** Added to the level's exposure compensation (steps). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Film")
	float Exposure = 0.0f;

	/** Pictures are taken while this file exists in Folder (empty: always). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Film")
	FString WhileFile;

protected:
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;

private:
	struct FView
	{
		FString Name;
		bool bWide = false;
		int32 Index = 0;
		double Distance = 5, Angle = 0, Up = 0;    // Up: metres (follow) or degrees (wide)
		double Azimuth = 0, Lift = 0, Side = 1;
		TArray<int32> With;                 // the others of a wide view
		TArray<double> Weight;
		FVector Middle = FVector::ZeroVector;
		FVector2D Heading = FVector2D(1, 0);
		double Far = 0;
		FVector Last = FVector::ZeroVector; // the target at the last frame
		USceneCaptureComponent2D* Camera = nullptr;
	};
	void Move(FView& V, const TArray<FVector>& At, double Dt);

	TArray<FView> Shots;
	TArray<TWeakObjectPtr<USceneComponent>> Parts;
	int32 Frame = 0;
	int32 Warm = 0;
	double SunAzimuth = 0;              // where the sun stands, deg, Unreal's axes
	int64 LastNs = 0;
	bool bReady = false;
};
