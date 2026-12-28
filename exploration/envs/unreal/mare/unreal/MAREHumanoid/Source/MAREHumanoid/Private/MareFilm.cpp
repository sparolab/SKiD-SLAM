#include "MareFilm.h"

#include "Async/Async.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/DirectionalLight.h"
#include "Engine/PostProcessVolume.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GncSimTimeLibrary.h"
#include "HAL/FileManager.h"
#include "IImageWrapper.h"
#include "IImageWrapperModule.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Modules/ModuleManager.h"

DEFINE_LOG_CATEGORY_STATIC(LogMareFilm, Log, All);

AMareFilm::AMareFilm()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_LastDemotable;   // after the physics and the meshes
	SetRootComponent(CreateDefaultSubobject<USceneComponent>(TEXT("Root")));
}

void AMareFilm::BeginPlay()
{
	Super::BeginPlay();
	float Brightest = 0;
	for (TActorIterator<ADirectionalLight> It(GetWorld()); It; ++It)
		if (It->GetLightComponent() && It->GetLightComponent()->Intensity > Brightest)
		{
			Brightest = It->GetLightComponent()->Intensity;
			const FVector D = -It->GetActorForwardVector();
			SunAzimuth = FMath::RadiansToDegrees(FMath::Atan2(D.Y, D.X));
		}
	float Bias = 0;
	for (TActorIterator<APostProcessVolume> It(GetWorld()); It; ++It)
		if (It->bEnabled && It->bUnbound && It->Settings.bOverride_AutoExposureBias)
			Bias = It->Settings.AutoExposureBias;
	UE_LOG(LogMareFilm, Log, TEXT("sun at azimuth %.0f deg, the level's exposure compensation %.2f, here %+.2f"), SunAzimuth, Bias, Exposure);
	for (const FString& Text : Views)
	{
		TArray<FString> W;
		Text.ParseIntoArrayWS(W);
		if (W.Num() != 7 || (W[1] != TEXT("follow") && W[1] != TEXT("wide")))
		{
			UE_LOG(LogMareFilm, Error, TEXT("'%s': NAME follow INDEX DISTANCE ANGLE UP FOV, or NAME wide INDEX,INDEX DISTANCE ANGLE DOWN FOV"), *Text);
			continue;
		}
		FView V;
		V.Name = W[0];
		V.bWide = W[1] == TEXT("wide");
		TArray<FString> Who;
		W[2].ParseIntoArray(Who, TEXT(","));
		for (const FString& I : Who)
			V.With.Add(FCString::Atoi(*I));
		V.Index = V.With[0];
		V.Distance = FCString::Atod(*W[3]);
		V.Angle = FCString::Atod(*W[4]);
		V.Up = FCString::Atod(*W[5]);
		UTextureRenderTarget2D* T = NewObject<UTextureRenderTarget2D>(this);
		T->RenderTargetFormat = RTF_RGBA8_SRGB;
		T->InitAutoFormat(Width, Height);
		T->UpdateResourceImmediate(true);
		V.Camera = NewObject<USceneCaptureComponent2D>(this, *FString::Printf(TEXT("Camera_%s"), *V.Name));
		V.Camera->SetupAttachment(GetRootComponent());
		V.Camera->SetUsingAbsoluteLocation(true);
		V.Camera->SetUsingAbsoluteRotation(true);
		V.Camera->TextureTarget = T;
		V.Camera->CaptureSource = ESceneCaptureSource::SCS_FinalColorLDR;
		V.Camera->FOVAngle = FCString::Atof(*W[6]);
		V.Camera->PostProcessSettings.bOverride_AutoExposureBias = true;
		V.Camera->PostProcessSettings.AutoExposureBias = Bias + Exposure;
		V.Camera->bCaptureEveryFrame = false;
		V.Camera->bCaptureOnMovement = false;
		V.Camera->bAlwaysPersistRenderingState = true;   // exposure, anti-aliasing and light from frame to frame
		V.Camera->ShowFlags.SetMotionBlur(false);
		V.Camera->RegisterComponent();
		IFileManager::Get().MakeDirectory(*(Folder / V.Name), true);
		Shots.Add(V);
	}
}

void AMareFilm::Move(FView& V, const TArray<FVector>& At, double Dt)
{
	const bool bFirst = Warm == 0;
	auto Ease = [&](double Seconds) { return bFirst ? 1.0 : 1.0 - FMath::Exp(-Dt / Seconds); };
	const FVector P = At[V.Index];
	FCollisionQueryParams Q(NAME_None, true);
	for (AActor* A : Actors)
		Q.AddIgnoredActor(A);
	FVector Eye, Look;
	double Distance = V.Distance;
	if (!V.bWide)
	{
		const FVector2D Step(P.X - V.Last.X, P.Y - V.Last.Y);
		// Only real steps count as its direction, not the sway.
		if (bFirst)
			V.Heading = FVector2D(Parts[V.Index]->GetForwardVector()).GetSafeNormal();
		else if (Dt > 0 && Step.Size() / Dt > 12.0)
			V.Heading = (V.Heading + (Step.GetSafeNormal() - V.Heading) * Ease(3.0)).GetSafeNormal();
		V.Last = P;
		V.Middle += (P - V.Middle) * Ease(0.6);
		const double Front = FMath::RadiansToDegrees(FMath::Atan2(V.Heading.Y, V.Heading.X));
		auto FromSun = [&](double Side) { return FMath::Abs(FRotator::NormalizeAxis(Front + Side * V.Angle - SunAzimuth)); };
		if (FromSun(-V.Side) + 25.0 < FromSun(V.Side))
			V.Side = -V.Side;
		const double Turn = FRotator::NormalizeAxis(Front + V.Side * V.Angle - V.Azimuth);
		V.Azimuth += bFirst ? Turn : FMath::Clamp(Turn * Ease(2.0), -20.0 * Dt, 20.0 * Dt);     // round the robot, never through it
		const double Az = FMath::DegreesToRadians(V.Azimuth);
		Look = V.Middle;
		Eye = V.Middle + FVector(FMath::Cos(Az) * Distance, FMath::Sin(Az) * Distance, V.Up) * 100;
	}
	else
	{
		if (V.Weight.Num() != At.Num())
			V.Weight.Init(0.0, At.Num());
		FVector Sum = FVector::ZeroVector;
		double All = 0;
		for (int32 I = 0; I < At.Num(); ++I)
		{
			const double Near = 1.0 - FMath::SmoothStep(800.0, 1300.0, FVector::Dist2D(At[I], P));
			V.Weight[I] += ((I == V.Index ? 1.0 : V.With.Contains(I) ? Near : 0.0) - V.Weight[I]) * Ease(4.0);
			Sum += At[I] * V.Weight[I];
			All += V.Weight[I];
		}
		const FVector Mean = Sum / All;
		double R = 0;
		for (int32 I = 0; I < At.Num(); ++I)
			R = FMath::Max(R, V.Weight[I] * FVector::Dist2D(At[I], Mean));
		V.Middle += (Mean - V.Middle) * Ease(1.5);
		V.Far += (FMath::Max(Distance * 100, 1.2 * R / FMath::Tan(FMath::DegreesToRadians(V.Camera->FOVAngle / 2)) + 300) - V.Far) * Ease(3.0);
		const double Az = FMath::DegreesToRadians(SunAzimuth + V.Angle), El = FMath::DegreesToRadians(V.Up);
		Look = V.Middle;
		Eye = V.Middle + FVector(FMath::Cos(Az) * FMath::Cos(El), FMath::Sin(Az) * FMath::Cos(El), FMath::Sin(El)) * V.Far;
	}
	// Not into the ground or a rock, and over what stands between the camera and the robot.
	double Need = 0;
	FHitResult Hit;
	if (GetWorld()->LineTraceSingleByChannel(Hit, Eye + FVector(0, 0, 3000), Eye - FVector(0, 0, 3000), ECC_Visibility, Q))
		Need = FMath::Max(0.0, Hit.Location.Z + 80.0 - Eye.Z);
	while (Need < 600.0 && GetWorld()->LineTraceTestByChannel(Look + FVector(0, 0, 40), Eye + FVector(0, 0, Need), ECC_Visibility, Q))
		Need += 40.0;
	V.Lift += (Need - V.Lift) * Ease(Need > V.Lift ? 0.5 : 2.5);
	Eye.Z += V.Lift;
	V.Camera->SetWorldLocationAndRotation(Eye, (Look - Eye).Rotation());
}

void AMareFilm::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (!bReady)
	{
		Parts.Reset();
		for (int32 I = 0; I < Actors.Num(); ++I)
			for (UActorComponent* C : Actors[I]->GetComponents())
				if (USceneComponent* S = Cast<USceneComponent>(C))
					if (S->GetName() == Targets[I])
					{
						Parts.Add(S);
						break;
					}
		bReady = Parts.Num() == Actors.Num() && Shots.Num() > 0;
		return;
	}
	const int64 Ns = FCString::Atoi64(*UGncSimTimeLibrary::GetSimTimeNsString(this));
	if (Ns == LastNs)
		return;
	const double Dt = LastNs ? (Ns - LastNs) * 1e-9 : 0.0;
	LastNs = Ns;
	TArray<FVector> At;
	for (const TWeakObjectPtr<USceneComponent>& P : Parts)
		At.Add(P->GetComponentLocation());
	for (FView& V : Shots)
		Move(V, At, Dt);
	++Warm;
	if (!WhileFile.IsEmpty() && !IFileManager::Get().FileExists(*(Folder / WhileFile)))
		return;
	FString Line = FString::Printf(TEXT("%d,%.6f"), Frame, Ns * 1e-9);
	for (FView& V : Shots)
	{
		V.Camera->CaptureScene();
		TSharedRef<TArray<FColor>> Pixels = MakeShared<TArray<FColor>>();
		V.Camera->TextureTarget->GameThread_GetRenderTargetResource()->ReadPixels(*Pixels);
		const FString File = Folder / V.Name / FString::Printf(TEXT("%06d.jpg"), Frame);
		IImageWrapperModule& Module = FModuleManager::LoadModuleChecked<IImageWrapperModule>(TEXT("ImageWrapper"));
		Async(EAsyncExecution::ThreadPool, [Pixels, File, W = Width, H = Height, &Module]()
		{
			const TSharedPtr<IImageWrapper> Jpg = Module.CreateImageWrapper(EImageFormat::JPEG);
			if (Jpg->SetRaw(Pixels->GetData(), Pixels->Num() * sizeof(FColor), W, H, ERGBFormat::BGRA, 8))
				FFileHelper::SaveArrayToFile(Jpg->GetCompressed(93), *File);
		});
		const FVector E = V.Camera->GetComponentLocation() / 100;
		const FRotator R = V.Camera->GetComponentRotation();
		Line += FString::Printf(TEXT(",%.3f,%.3f,%.3f,%.2f,%.2f"), E.X, E.Y, E.Z, R.Yaw, R.Pitch);
	}
	FFileHelper::SaveStringToFile(Line + TEXT("\n"), *(Folder / TEXT("frames.csv")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
		&IFileManager::Get(), FILEWRITE_Append);
	++Frame;
}
