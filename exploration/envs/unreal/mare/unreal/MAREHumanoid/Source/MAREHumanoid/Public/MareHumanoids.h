#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "MareHumanoids.generated.h"

class AAMjManager;
class AMjArticulation;
class AMjHeightfieldActor;
class UUnrealLidarCam;
struct FMareHumanoid;
struct FMareWalkPolicy;

/**
 * The Unitree H1s of a MARE level (one actor for all of them, spawned by unreal/spawn_humanoids.py before Play).
 *
 * - Physics: all H1s are in URLab's one MuJoCo model. URLab's own loop stays paused; every frame this actor steps the
 *   model up to the frame's simulation time (GncSimTime, the clock of /clock and of every MARE sensor), so an H1 shares
 *   the clock with the Chaos rovers of the level.
 * - Terrain: one heightfield per H1 (MARE's AMareRollingTerrain keeps it around its robot); an H1 only touches its own.
 * - Walking: NVIDIA's Isaac Lab policy Isaac-Velocity-Rough-H1-v0 at 50 Hz of simulation time, with the simulator's
 *   base velocity and a height scan of the heightfield; joint targets go to the model's position actuators. Commands are ramped;
 *   the yaw rate is held as a heading and the forward speed by an integral, which take out the policy's own bias.
 * - Link: TCP client to nodes/h1_link.py, one port per H1. In: 'H1CM' + float32 vx, wz. Out, once per frame, the state
 *   of torso_link and the IMU samples of the frame's substeps (layout: FStateHeader, FImuSample in the .cpp).
 * - Lidar: an UnrealLidarCam on torso_link.
 */
UCLASS(meta = (DisplayName = "MARE Humanoids"))
class MAREHUMANOID_API AMareHumanoids : public AActor
{
	GENERATED_BODY()

public:
	AMareHumanoids();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	TArray<TObjectPtr<AMjArticulation>> Robots;

	/** Terrains[i]: the heightfield Robots[i] walks on. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	TArray<TObjectPtr<AMjHeightfieldActor>> Terrains;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	TArray<int32> LinkPorts;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	TArray<int32> LidarPorts;

	/** Actor weights written by exploration/sharp/humanoid/export_policy.py. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	FString PolicyFile;

	/** Every H1's pose and joint angles once per frame (float64: time [s], then per robot root x y z, qw qx qy qz, 19 joints in the
	 *  policy's order, MuJoCo's world), e.g. to film a run afterwards. Empty: off. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	FString RecordFile;

	/** Stand on a zero command with sharp/humanoid/stand_mode instead of the walking policy. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	bool bStandMode = false;

	/** MuJoCo's noslip_iterations. 0: its soft friction lets a standing robot creep downhill, about 1 cm/s on 10 deg. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	int32 NoslipIterations = 0;

	/** If set: every control step (50 Hz). A line of text with the layout, then per step float64 time and per robot 304 float32:
	 *  mode (1 stand mode, 0 policy, 2 policy after the stand mode), raw command v, w, the policy's command v, w after ramp and corrections
	 *  (0, 0 in the stand mode), speed correction, load of the left and right foot [N], ways out so far, the 256 observations, 19 actions, 19 joint
	 *  targets, fallen. In the stand mode the observations are what the policy would have seen, with a zero command. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	FString ControlFile;

	/** Commands older than this (simulation seconds) count as zero. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Humanoid")
	float CommandTimeout = 0.5f;

	/** Lidar in torso_link, ROS axes: metres, and roll, pitch, yaw in degrees. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lidar")
	FVector LidarXyz = FVector(0.05, 0.0, 0.75);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lidar")
	FVector LidarRpy = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lidar")
	float LidarHorizontalFov = 360.0f;

	/** Symmetric about the sensor's horizontal plane; nodes/unreal_lidar.py crops it to the sensor's own range. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lidar")
	float LidarVerticalFov = 60.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lidar")
	int32 LidarColumns = 1024;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lidar")
	int32 LidarChannels = 128;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lidar")
	float LidarRateHz = 10.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Lidar")
	float LidarMaxRange = 100.0f;

	/** Imports an MJCF file as a URLab Blueprint (once per path); returns its class path, or "" and logs the error. */
	UFUNCTION(BlueprintCallable, Category = "Humanoid")
	static FString ImportMjcf(const FString& XmlPath);

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void Tick(float DeltaSeconds) override;

private:
	bool Bind();
	void AddLidar(int32 Index);
	void Step(int64 NowNs);

	TArray<TSharedPtr<FMareHumanoid>> Bots;
	TSharedPtr<FMareWalkPolicy> Policy;
	TUniquePtr<FArchive> Record;
	TUniquePtr<FArchive> ControlRecord;
	TWeakObjectPtr<AAMjManager> Manager;
	int64 StateNs = 0;          // simulation time of the MuJoCo state
	int64 StepNs = 2000000;
	int64 Tick50 = 0;           // substeps since the start
	int64 Frames = 0;
	bool bBound = false;
	bool bFailed = false;
};
