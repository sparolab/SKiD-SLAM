#include "MareHumanoids.h"
#include "stand_mode.h"          // sharp/humanoid/stand_mode, copied beside this file by scripts/setup_h1.sh

#include "Common/TcpSocketBuilder.h"
#include "EngineUtils.h"
#include "GncSimTimeLibrary.h"
#include "HAL/FileManager.h"
#include "Interfaces/IPv4/IPv4Address.h"
#include "Misc/FileHelper.h"
#include "MjLevelOps.h"
#include "MuJoCo/Components/Bodies/MjBody.h"
#include "MuJoCo/Components/QuickConvert/AMjHeightfieldActor.h"
#include "MuJoCo/Core/AMjManager.h"
#include "MuJoCo/Core/MjArticulation.h"
#include "MuJoCo/Core/MjPhysicsEngine.h"
#include "Sockets.h"
#include "SocketSubsystem.h"
#include "Transport/ShmPublishTransport.h"
#include "Transport/ZmqPublishTransport.h"
#include "UnrealLidarCam.h"
#include "mujoco/mujoco.h"

DEFINE_LOG_CATEGORY_STATIC(LogMareHumanoid, Log, All);

namespace
{
	constexpr int32 NJ = 19;
	// Isaac Lab's joint order (breadth first), with the default pose and the action scale of its H1 environment.
	const TCHAR* JointNames[NJ] = {
		TEXT("left_hip_yaw"), TEXT("right_hip_yaw"), TEXT("torso"), TEXT("left_hip_roll"), TEXT("right_hip_roll"),
		TEXT("left_shoulder_pitch"), TEXT("right_shoulder_pitch"), TEXT("left_hip_pitch"), TEXT("right_hip_pitch"),
		TEXT("left_shoulder_roll"), TEXT("right_shoulder_roll"), TEXT("left_knee"), TEXT("right_knee"),
		TEXT("left_shoulder_yaw"), TEXT("right_shoulder_yaw"), TEXT("left_ankle"), TEXT("right_ankle"),
		TEXT("left_elbow"), TEXT("right_elbow")};
	const double DefaultPos[NJ] = {0, 0, 0, 0, 0, 0.28, 0.28, -0.28, -0.28, 0, 0, 0.79, 0.79, 0, 0, -0.52, -0.52, 0.52, 0.52};
	constexpr double ActionScale = 0.5;
	constexpr int32 PolicySteps = 10;        // substeps of 2 ms per policy step (50 Hz)
	constexpr int32 ScanX = 17, ScanY = 11;  // height scan: 1.6 x 1.0 m, 0.1 m apart, x fastest
	constexpr int32 NObs = 12 + 3 * NJ + ScanX * ScanY;
	constexpr int32 ImuSubsteps = 2;         // IMU sample = mean of 2 substeps: 250 Hz
	constexpr double HeadingGain = 1.5;      // 1/s; Isaac Lab's 0.5 fell in 39 of 240 simulated turns on 7-12 deg slopes, 1.5 in 22
	constexpr double RampV = 0.3, RampW = 0.5;   // m/s^2, rad/s^2: command steps made it fall in 10 of 240 simulated walks, ramps in none
	constexpr double SpeedGain = 0.3;        // 1/s, integral of the forward speed error
	constexpr double SpeedBias = 0.1;        // m/s the policy walks slower than told, also at zero: start value of the integral
	constexpr double StandHeight = 1.06;     // pelvis above the ground at the start (m)

#pragma pack(push, 1)
	struct FStateHeader
	{
		uint8 Magic[4];      // 'H1ST'
		uint8 Version;       // 1
		uint8 Fallen;        // 1 once the robot has fallen (tilt > 50 deg or pelvis < 0.6 m above the ground)
		uint16 NumImu;       // FImuSample records after this header
		uint64 StampNs;      // simulation time, ns since the Unix epoch
		double Pos[3];       // torso_link in MuJoCo's world (x, y, z = Unreal x, -y, z), m
		double Quat[4];      // w x y z
		float Vel[3];        // torso_link's velocity in its own frame, m/s
		float Omega[3];      // rad/s
		float PelvisHeight;  // above the heightfield, m
		float Tilt;          // pelvis, deg
	};
	struct FImuSample
	{
		uint64 StampNs;
		float Acc[3];        // specific force in the imu site's frame (torso_link's axes), m/s^2
		float Gyro[3];       // rad/s
	};
	struct FCommand
	{
		uint8 Magic[4];      // 'H1CM'
		float V, W;          // m/s, rad/s
	};
#pragma pack(pop)
	static_assert(sizeof(FStateHeader) == 104, "layout shared with nodes/h1_link.py");
	static_assert(sizeof(FImuSample) == 32, "layout shared with nodes/h1_link.py");
	static_assert(sizeof(FCommand) == 12, "layout shared with nodes/h1_link.py");
}

/**
 * Fits the world body's collision-tree boxes to where its geoms are now. MareRollingTerrain moves a heightfield and its
 * geom bounds but not this tree, which MuJoCo tests first: a robot fell through the ground once it left the first patch.
 */
static void FitWorldTree(mjModel* M)
{
	double Lo[3] = {1e10, 1e10, 1e10}, Hi[3] = {-1e10, -1e10, -1e10};
	for (int32 G = 0; G < M->ngeom && M->geom_bodyid[G] == 0; ++G)
		for (int32 I = 0; I < 3; ++I)
		{
			const double C = M->geom_pos[3 * G + I] + M->geom_aabb[6 * G + I], H = M->geom_aabb[6 * G + 3 + I];
			Lo[I] = FMath::Min(Lo[I], C - H);
			Hi[I] = FMath::Max(Hi[I], C + H);
		}
	for (int32 N = M->body_bvhadr[0]; N >= 0 && N < M->body_bvhadr[0] + M->body_bvhnum[0]; ++N)
		for (int32 I = 0; I < 3; ++I)
		{
			M->bvh_aabb[6 * N + I] = 0.5 * (Lo[I] + Hi[I]);
			M->bvh_aabb[6 * N + 3 + I] = 0.5 * (Hi[I] - Lo[I]);
		}
}

/** Multilayer perceptron with ELU between the layers (file: 'H1PI', layers, then out, in, W (row-major), b per layer). */
struct FMareWalkPolicy
{
	struct FLayer
	{
		int32 Out = 0, In = 0;
		TArray<float> Wt, B;   // Wt[i * Out + o]
	};
	TArray<FLayer> Layers;
	TArray<float> A, Next;

	bool Load(const FString& Path)
	{
		TArray<uint8> Raw;
		if (!FFileHelper::LoadFileToArray(Raw, *Path) || Raw.Num() < 8 || FMemory::Memcmp(Raw.GetData(), "H1PI", 4) != 0)
			return false;
		int64 At = 4;
		auto Read = [&](void* To, int64 Bytes)
		{
			if (At + Bytes > Raw.Num())
				return false;
			FMemory::Memcpy(To, Raw.GetData() + At, Bytes);
			At += Bytes;
			return true;
		};
		uint32 Count = 0;
		if (!Read(&Count, 4) || Count == 0 || Count > 16)
			return false;
		for (uint32 L = 0; L < Count; ++L)
		{
			uint32 Dim[2];
			if (!Read(Dim, 8) || Dim[0] == 0 || Dim[1] == 0 || Dim[0] > 4096 || Dim[1] > 4096)
				return false;
			FLayer& Y = Layers.AddDefaulted_GetRef();
			Y.Out = Dim[0];
			Y.In = Dim[1];
			TArray<float> W;
			W.SetNumUninitialized(Y.Out * Y.In);
			Y.B.SetNumUninitialized(Y.Out);
			if (!Read(W.GetData(), int64(W.Num()) * 4) || !Read(Y.B.GetData(), int64(Y.Out) * 4))
				return false;
			Y.Wt.SetNumUninitialized(W.Num());
			for (int32 O = 0; O < Y.Out; ++O)
				for (int32 I = 0; I < Y.In; ++I)
					Y.Wt[I * Y.Out + O] = W[O * Y.In + I];
		}
		return Layers[0].In == NObs && Layers.Last().Out == NJ;
	}

	void Run(const float* Obs, double* Action)
	{
		A.SetNumUninitialized(NObs);
		FMemory::Memcpy(A.GetData(), Obs, NObs * sizeof(float));
		for (int32 L = 0; L < Layers.Num(); ++L)
		{
			const FLayer& Y = Layers[L];
			Next = Y.B;
			float* N = Next.GetData();
			for (int32 I = 0; I < Y.In; ++I)
			{
				const float X = A[I];
				const float* W = Y.Wt.GetData() + I * Y.Out;
				for (int32 O = 0; O < Y.Out; ++O)
					N[O] += W[O] * X;
			}
			if (L + 1 < Layers.Num())
				for (int32 O = 0; O < Y.Out; ++O)
					if (N[O] < 0.f)
						N[O] = FMath::Exp(N[O]) - 1.f;
			Swap(A, Next);
		}
		for (int32 J = 0; J < NJ; ++J)
			Action[J] = A[J];
	}
};

/** One H1: its addresses in the MuJoCo model, its controller state and its TCP link. */
struct FMareHumanoid
{
	FString Name;
	int32 Pelvis = -1, Torso = -1, RootQ = -1, RootV = -1, HGeom = -1, HField = -1, Gyro = -1, Acc = -1;
	int32 Q[NJ], V[NJ], Act[NJ], Feet[2] = {-1, -1};

	double Action[NJ] = {}, Target[NJ] = {};
	float CmdV = 0.f, CmdW = 0.f;
	int64 CmdNs = 0;
	bool bFallen = false;
	double V0 = 0.0, W0 = 0.0;               // the ramped command
	double SpeedOffset = SpeedBias;          // added to the policy's forward command, m/s
	H1Stand* Stand = nullptr;                // the stand mode; null: the policy stands
	int32 Mode = 0;                          // of the last control step: 1 stand mode, 0 policy, 2 policy after the stand mode
	float Obs[NObs] = {};                    // of the last control step
	double RawV = 0.0, RawW = 0.0, Loads[2] = {};
	double Heading = 0.0;                    // commanded pelvis heading, rad: the integral of the yaw-rate command

	TArray<FImuSample> Imu;
	double AccSum[3] = {}, GyroSum[3] = {};
	int64 ImuFirstNs = 0;
	int32 ImuCount = 0;

	int32 Port = 0;
	FSocket* Socket = nullptr;
	bool bConnected = false;
	double DialTime = -10.0;
	TArray<uint8> Unsent, Inbox;

	~FMareHumanoid()
	{
		if (Stand)
			h1_stand_delete(Stand);
	}

	/** Normal force (N) between a body and the robot's terrain, from the contacts of the last step. */
	double Load(const mjModel* M, const mjData* D, int32 Body) const
	{
		double Sum = 0.0;
		for (int32 I = 0; I < D->ncon; ++I)
		{
			const int32 G0 = D->contact[I].geom[0], G1 = D->contact[I].geom[1];
			if ((G0 == HGeom && G1 >= 0 && M->geom_bodyid[G1] == Body) || (G1 == HGeom && G0 >= 0 && M->geom_bodyid[G0] == Body))
			{
				mjtNum F[6];
				mj_contactForce(M, D, I, F);
				Sum += F[0];
			}
		}
		return Sum;
	}

	/** Terrain height (m) under a point of MuJoCo's world, from the robot's heightfield. */
	double GroundZ(const mjModel* M, double X, double Y) const
	{
		const int32 Nr = M->hfield_nrow[HField], Nc = M->hfield_ncol[HField];
		const double Sx = M->hfield_size[4 * HField], Sy = M->hfield_size[4 * HField + 1], Sz = M->hfield_size[4 * HField + 2];
		const mjtNum* P = M->geom_pos + 3 * HGeom;
		const double U = FMath::Clamp((X - P[0] + Sx) / (2 * Sx) * (Nc - 1), 0.0, Nc - 1.001);
		const double W = FMath::Clamp((Y - P[1] + Sy) / (2 * Sy) * (Nr - 1), 0.0, Nr - 1.001);
		const int32 I = int32(W), J = int32(U);
		const double Fi = W - I, Fj = U - J;
		const float* H = M->hfield_data + M->hfield_adr[HField];
		const double H0 = H[I * Nc + J] * (1 - Fj) + H[I * Nc + J + 1] * Fj;
		const double H1 = H[(I + 1) * Nc + J] * (1 - Fj) + H[(I + 1) * Nc + J + 1] * Fj;
		return P[2] + Sz * (H0 * (1 - Fi) + H1 * Fi);
	}

	/** Command -> joint targets: the stand mode on a zero command, else the walking policy. Needs the kinematics of D's current qpos. */
	void Control(const mjModel* M, const mjData* D, FMareWalkPolicy& Policy, double Vx, double Wz)
	{
		const double Dt = PolicySteps * M->opt.timestep;
		RawV = Vx;
		RawW = Wz;
		for (int32 F = 0; F < 2; ++F)
			Loads[F] = Load(M, D, Feet[F]);
		Mode = 0;
		if (Stand)                           // on the raw command, before ramps and corrections
		{
			double Angles[NJ], Speeds[NJ], Hold[NJ];
			for (int32 J = 0; J < NJ; ++J)
			{
				Angles[J] = D->qpos[Q[J]];
				Speeds[J] = D->qvel[V[J]];
			}
			Mode = h1_stand_step(Stand, Dt, Vx, Wz, D->qpos + RootQ + 3, D->qvel + RootV + 3, Angles, Speeds, Loads, Hold);
			if (Mode == 1)
			{
				Observe(M, D, 0.0, 0.0);
				h1_stand_action(Hold, DefaultPos, Action);
				for (int32 J = 0; J < NJ; ++J)
					Target[J] = Hold[J];
				return;
			}
			if (Mode == 2)                   // the policy's command handling starts anew
			{
				mjtNum Rot[9];
				mju_quat2Mat(Rot, D->qpos + RootQ + 3);
				Heading = FMath::Atan2(Rot[3], Rot[0]);
				V0 = W0 = 0.0;
				SpeedOffset = SpeedBias;
			}
		}
		Vx = V0 += FMath::Clamp(Vx - V0, -RampV * Dt, RampV * Dt);
		Wz = W0 += FMath::Clamp(Wz - W0, -RampW * Dt, RampW * Dt);
		mjtNum R[9], Vb[3];
		mju_quat2Mat(R, D->qpos + RootQ + 3);
		mju_mulMatTVec3(Vb, R, D->qvel + RootV);
		// The policy alone turns at up to 0.1 rad/s when told to go straight: hold the integrated heading.
		const double Now = FMath::Atan2(R[3], R[0]);
		const double Error = FMath::Clamp(FMath::UnwindRadians(Heading + Wz * Dt - Now), -1.0, 1.0);
		Heading = Now + Error;
		Wz = FMath::Clamp(Wz + HeadingGain * Error, -1.0, 1.0);
		// It also walks about 0.1 m/s slower than told, backwards at zero: integrate the speed error.
		SpeedOffset = FMath::Clamp(SpeedOffset + SpeedGain * (Vx - Vb[0]) * Dt, -0.2, 0.3);
		Vx = FMath::Clamp(Vx + SpeedOffset, -0.3, 1.0);
		Observe(M, D, Vx, Wz);
		Policy.Run(Obs, Action);
		for (int32 J = 0; J < NJ; ++J)
			Target[J] = DefaultPos[J] + ActionScale * Action[J];
	}

	/** Obs: the observation of Isaac-Velocity-Rough-H1-v0 with the command Vx, Wz. */
	void Observe(const mjModel* M, const mjData* D, double Vx, double Wz)
	{
		int32 K = 0;
		mjtNum R[9], Vb[3];
		mju_quat2Mat(R, D->qpos + RootQ + 3);
		mju_mulMatTVec3(Vb, R, D->qvel + RootV);
		for (int32 I = 0; I < 3; ++I)
			Obs[K++] = Vb[I];
		for (int32 I = 0; I < 3; ++I)
			Obs[K++] = D->qvel[RootV + 3 + I];
		for (int32 I = 0; I < 3; ++I)
			Obs[K++] = -R[6 + I];              // gravity direction in the pelvis
		Obs[K++] = Vx;
		Obs[K++] = 0.f;
		Obs[K++] = Wz;
		for (int32 J = 0; J < NJ; ++J)
			Obs[K++] = D->qpos[Q[J]] - DefaultPos[J];
		for (int32 J = 0; J < NJ; ++J)
			Obs[K++] = D->qvel[V[J]];
		for (int32 J = 0; J < NJ; ++J)
			Obs[K++] = Action[J];
		const mjtNum* Tp = D->xpos + 3 * Torso;
		const mjtNum* Tr = D->xmat + 9 * Torso;
		const double Yaw = FMath::Atan2(Tr[3], Tr[0]), C = FMath::Cos(Yaw), S = FMath::Sin(Yaw);
		for (int32 Iy = 0; Iy < ScanY; ++Iy)
			for (int32 Ix = 0; Ix < ScanX; ++Ix)
			{
				const double Gx = -0.8 + 0.1 * Ix, Gy = -0.5 + 0.1 * Iy;
				const double Z = GroundZ(M, Tp[0] + C * Gx - S * Gy, Tp[1] + S * Gx + C * Gy);
				Obs[K++] = FMath::Clamp(Tp[2] - Z - 0.5, -1.0, 1.0);
			}
		check(K == NObs);
	}

	/** One control step for ControlFile. */
	void WriteControl(FArchive& To) const
	{
		double Seconds = 0.0;
		int32 Out = 0;
		if (Stand)
			h1_stand_info(Stand, &Seconds, &Out);
		TArray<float, TInlineAllocator<320>> Row = {float(Mode), float(RawV), float(RawW), Obs[9], Obs[11], float(SpeedOffset), float(Loads[0]), float(Loads[1]), float(Out)};
		Row.Append(Obs, NObs);
		for (int32 J = 0; J < NJ; ++J)
			Row.Add(Action[J]);
		for (int32 J = 0; J < NJ; ++J)
			Row.Add(Target[J]);
		Row.Add(bFallen ? 1.f : 0.f);
		To.Serialize(Row.GetData(), Row.Num() * sizeof(float));
	}

	void Disconnect()
	{
		if (Socket)
		{
			Socket->Close();
			ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->DestroySocket(Socket);
			Socket = nullptr;
		}
		if (bConnected)
			UE_LOG(LogMareHumanoid, Log, TEXT("%s: link to port %d closed"), *Name, Port);
		bConnected = false;
		CmdV = CmdW = 0.f;
		Unsent.Reset();
		Inbox.Reset();
	}

	/** Dials the node, reads commands. Never blocks. */
	void Poll(int64 NowNs)
	{
		const double Wall = FPlatformTime::Seconds();
		if (!Socket)
		{
			if (Wall - DialTime < 1.0)
				return;
			DialTime = Wall;
			Socket = FTcpSocketBuilder(TEXT("MareHumanoid")).AsNonBlocking().WithSendBufferSize(1 << 18).Build();
			if (!Socket)
				return;
			Socket->SetNoDelay(true);
			TSharedRef<FInternetAddr> Addr = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->CreateInternetAddr();
			Addr->SetIp(FIPv4Address(127, 0, 0, 1).Value);
			Addr->SetPort(Port);
			Socket->Connect(*Addr);
			return;
		}
		const ESocketConnectionState State = Socket->GetConnectionState();
		if (State != SCS_Connected)
		{
			if (bConnected || State == SCS_ConnectionError || Wall - DialTime > 3.0)
				Disconnect();
			return;
		}
		if (!bConnected)
		{
			bConnected = true;
			UE_LOG(LogMareHumanoid, Log, TEXT("%s: connected to port %d"), *Name, Port);
		}
		uint8 Buffer[1024];
		uint32 Pending = 0;
		while (Socket->HasPendingData(Pending))
		{
			int32 Got = 0;
			if (!Socket->Recv(Buffer, sizeof(Buffer), Got) || Got <= 0)
			{
				Disconnect();
				return;
			}
			Inbox.Append(Buffer, Got);
		}
		int32 At = 0;
		while (Inbox.Num() - At >= int32(sizeof(FCommand)))
		{
			FCommand C;
			FMemory::Memcpy(&C, Inbox.GetData() + At, sizeof(C));
			if (FMemory::Memcmp(C.Magic, "H1CM", 4) != 0)
			{
				++At;                      // resynchronise
				continue;
			}
			At += sizeof(FCommand);
			if (FMath::IsFinite(C.V) && FMath::IsFinite(C.W))
			{
				CmdV = FMath::Clamp(C.V, 0.f, 1.f);      // the policy's training range
				CmdW = FMath::Clamp(C.W, -1.f, 1.f);
				CmdNs = NowNs;
			}
		}
		Inbox.RemoveAt(0, At, EAllowShrinking::No);
	}

	void Send(const FStateHeader& Header)
	{
		if (!bConnected)
		{
			Imu.Reset();
			return;
		}
		if (Unsent.Num() < 1 << 20)        // a stalled node loses whole packets, never parts of one
		{
			Unsent.Append(reinterpret_cast<const uint8*>(&Header), sizeof(Header));
			Unsent.Append(reinterpret_cast<const uint8*>(Imu.GetData()), Imu.Num() * sizeof(FImuSample));
		}
		else
		{
			UE_LOG(LogMareHumanoid, Warning, TEXT("%s: the node does not read; state packet dropped"), *Name);
		}
		Imu.Reset();
		int32 Sent = 0;
		if (Socket->Send(Unsent.GetData(), Unsent.Num(), Sent))
		{
			Unsent.RemoveAt(0, Sent, EAllowShrinking::No);
		}
		else
		{
			const ESocketErrors Error = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->GetLastErrorCode();
			if (Error != SE_EWOULDBLOCK && Error != SE_NO_ERROR)
				Disconnect();
		}
	}
};

AMareHumanoids::AMareHumanoids()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;   // before the manager moves the meshes, and before the lidars scan
}

FString AMareHumanoids::ImportMjcf(const FString& XmlPath)
{
	FString ClassPath, ShortName, Error;
	bool bNew = false;
	if (!URLabLevelOps::ImportXmlSync(XmlPath, false, ClassPath, ShortName, bNew, Error))
	{
		UE_LOG(LogMareHumanoid, Error, TEXT("%s: %s"), *XmlPath, *Error);
		return FString();
	}
	return ClassPath;
}

void AMareHumanoids::BeginPlay()
{
	Super::BeginPlay();
	Policy = MakeShared<FMareWalkPolicy>();
	if (!Policy->Load(PolicyFile))
	{
		UE_LOG(LogMareHumanoid, Error, TEXT("No usable policy in '%s' (scripts/setup.sh writes it)"), *PolicyFile);
		bFailed = true;
	}
	if (Terrains.Num() != Robots.Num() || LinkPorts.Num() != Robots.Num() || LidarPorts.Num() != Robots.Num() || Robots.Num() > 29)
	{
		UE_LOG(LogMareHumanoid, Error, TEXT("Terrains, LinkPorts and LidarPorts need one entry per robot (at most 29)"));
		bFailed = true;
	}
}

void AMareHumanoids::EndPlay(const EEndPlayReason::Type Reason)
{
	for (const TSharedPtr<FMareHumanoid>& B : Bots)
		B->Disconnect();
	Record.Reset();
	ControlRecord.Reset();
	Super::EndPlay(Reason);
}

bool AMareHumanoids::Bind()
{
	if (bBound || bFailed)
		return bBound;
	for (TActorIterator<AAMjManager> It(GetWorld()); It && !Manager.IsValid(); ++It)
		Manager = *It;
	if (!Manager.IsValid() || !Manager->IsInitialized())
		return false;
	Manager->SetPaused(true);
	// URLab's idle loop would build a state snapshot for its Python clients 500 times a second, walking the actors'
	// components off the game thread (it crashed the editor once). Nobody listens here: no publishers, a 10 Hz loop
	// (it still applies the terrain patches).
	for (const TObjectPtr<UURLabPublishTransport>& T : Manager->ManagerOwnedPublishTransports)
	{
		if (UURLabShmPublishTransport* Shm = Cast<UURLabShmPublishTransport>(T.Get()))
			Manager->UnregisterSnapshotPublisher(Shm);
		if (UURLabZmqPublishTransport* Zmq = Cast<UURLabZmqPublishTransport>(T.Get()))
			Manager->UnregisterSnapshotPublisher(Zmq);
	}
	Manager->bPublishersPaused = true;
	Manager->EffectiveStepMode = EStepMode::Direct;
	Manager->AddTickPrerequisiteActor(this);

	UMjPhysicsEngine* E = Manager->PhysicsEngine;
	FScopeLock Lock(&E->CallbackMutex);
	mjModel* M = E->GetModel();
	mjData* D = E->GetData();
	M->opt.timestep = 0.002;
	M->opt.integrator = mjINT_EULER;      // URLab's default, implicitfast, made the walking policy fall more often (7 of 80 against 1 of 80)
	M->opt.noslip_iterations = NoslipIterations;
	auto Fail = [this](const FString& Why)
	{
		UE_LOG(LogMareHumanoid, Error, TEXT("%s"), *Why);
		bFailed = true;
		Bots.Reset();
		return false;
	};
	for (int32 R = 0; R < Robots.Num(); ++R)
	{
		if (!Robots[R] || !Terrains[R])
			return Fail(FString::Printf(TEXT("Robot %d or its terrain is missing"), R));
		TSharedPtr<FMareHumanoid> B = MakeShared<FMareHumanoid>();
		B->Name = Robots[R]->GetName();
		B->Port = LinkPorts[R];
		const FString Prefix = Robots[R]->GetPrefixForDiagnostics();
		auto Id = [&](int Type, const TCHAR* Name) { return mj_name2id(M, Type, TCHAR_TO_UTF8(*(Prefix + Name))); };
		const int32 Root = Id(mjOBJ_JOINT, TEXT("floating_base")), Gyro = Id(mjOBJ_SENSOR, TEXT("imu_gyro")),
		            Acc = Id(mjOBJ_SENSOR, TEXT("imu_accel"));
		B->Pelvis = Id(mjOBJ_BODY, TEXT("pelvis"));
		B->Torso = Id(mjOBJ_BODY, TEXT("torso_link"));
		B->Feet[0] = Id(mjOBJ_BODY, TEXT("left_ankle_link"));
		B->Feet[1] = Id(mjOBJ_BODY, TEXT("right_ankle_link"));
		B->HField = mj_name2id(M, mjOBJ_HFIELD, TCHAR_TO_UTF8(*Terrains[R]->HFieldName));
		for (int32 G = 0; G < M->ngeom; ++G)
			if (M->geom_type[G] == mjGEOM_HFIELD && M->geom_dataid[G] == B->HField)
				B->HGeom = G;
		if (Root < 0 || Gyro < 0 || Acc < 0 || B->Pelvis < 0 || B->Torso < 0 || B->Feet[0] < 0 || B->Feet[1] < 0 || B->HField < 0 || B->HGeom < 0)
			return Fail(FString::Printf(TEXT("%s: model incomplete (joint %d, sensors %d %d, bodies %d %d, terrain %d %d)"),
				*B->Name, Root, Gyro, Acc, B->Pelvis, B->Torso, B->HField, B->HGeom));
		B->RootQ = M->jnt_qposadr[Root];
		B->RootV = M->jnt_dofadr[Root];
		B->Gyro = M->sensor_adr[Gyro];
		B->Acc = M->sensor_adr[Acc];
		for (int32 J = 0; J < NJ; ++J)
		{
			const int32 Jnt = Id(mjOBJ_JOINT, JointNames[J]), Act = Id(mjOBJ_ACTUATOR, JointNames[J]);
			if (Jnt < 0 || Act < 0)
				return Fail(FString::Printf(TEXT("%s: joint %s: id %d, actuator %d"), *B->Name, JointNames[J], Jnt, Act));
			B->Q[J] = M->jnt_qposadr[Jnt];
			B->V[J] = M->jnt_dofadr[Jnt];
			B->Act[J] = Act;
			B->Target[J] = DefaultPos[J];
		}
		if (bStandMode)
			B->Stand = h1_stand_new(-M->opt.gravity[2]);
		Bots.Add(B);
	}
	// Collision bits: terrain i touches robot i only (the patches overlap where robots are near each other).
	for (int32 R = 0; R < Bots.Num(); ++R)
	{
		const int32 Bit = 1 << (R + 1);
		M->geom_contype[Bots[R]->HGeom] = Bit;
		M->geom_conaffinity[Bots[R]->HGeom] = 0;
		const int32 Root = M->body_rootid[Bots[R]->Pelvis];
		for (int32 G = 0; G < M->ngeom; ++G)
			if (M->body_rootid[M->geom_bodyid[G]] == Root && M->geom_contype[G] != 0)
				M->geom_conaffinity[G] |= Bit;
	}
	for (int32 I = 0; I < M->nbody; ++I)
	{
		M->body_contype[I] = M->body_conaffinity[I] = 0;
		for (int32 G = M->body_geomadr[I]; G >= 0 && G < M->body_geomadr[I] + M->body_geomnum[I]; ++G)
		{
			M->body_contype[I] |= M->geom_contype[G];
			M->body_conaffinity[I] |= M->geom_conaffinity[G];
		}
	}
	// Start standing in the default pose where the actors were spawned.
	for (const TSharedPtr<FMareHumanoid>& B : Bots)
	{
		mjtNum* Q = D->qpos + B->RootQ;
		Q[2] = B->GroundZ(M, Q[0], Q[1]) + StandHeight;
		for (int32 J = 0; J < NJ; ++J)
			D->qpos[B->Q[J]] = DefaultPos[J];
		mjtNum Rot[9];
		mju_quat2Mat(Rot, Q + 3);
		B->Heading = FMath::Atan2(Rot[3], Rot[0]);
		UE_LOG(LogMareHumanoid, Log, TEXT("%s: bound, start (%.2f, %.2f, %.2f) m in MuJoCo's world"), *B->Name, Q[0], Q[1], Q[2]);
	}
	mju_zero(D->qvel, M->nv);
	mj_forward(M, D);
	StepNs = FMath::RoundToInt64(M->opt.timestep * 1e9);
	StateNs = FCString::Atoi64(*UGncSimTimeLibrary::GetSimTimeNsString(this));
	if (!RecordFile.IsEmpty())
		Record.Reset(IFileManager::Get().CreateFileWriter(*RecordFile));
	if (!ControlFile.IsEmpty())
	{
		ControlRecord.Reset(IFileManager::Get().CreateFileWriter(*ControlFile));
		if (ControlRecord)
		{
			const FTCHARToUTF8 Head(*FString::Printf(TEXT("H1CT 1 robots %d float32 per robot %d\n"), Bots.Num(), 10 + NObs + 2 * NJ));
			ControlRecord->Serialize(const_cast<char*>(reinterpret_cast<const char*>(Head.Get())), Head.Length());
		}
	}
	bBound = true;
	UE_LOG(LogMareHumanoid, Log, TEXT("%d humanoid(s), %d ns per step, gravity %.2f m/s^2, stand mode %s, noslip iterations %d"), Bots.Num(), int32(StepNs), M->opt.gravity[2], bStandMode ? TEXT("on") : TEXT("off"),
		M->opt.noslip_iterations);
	return true;
}

void AMareHumanoids::AddLidar(int32 Index)
{
	AMjArticulation* Robot = Robots[Index];
	USceneComponent* Torso = nullptr;
	for (UMjBody* Body : Robot->GetBodies())
		if (Body && Body->GetMjID() == Bots[Index]->Torso)
			Torso = Body;
	if (!Torso)
	{
		UE_LOG(LogMareHumanoid, Error, TEXT("%s: no torso_link component, no lidar"), *Robot->GetName());
		return;
	}
	UUnrealLidarCam* L = NewObject<UUnrealLidarCam>(Robot, TEXT("HumanoidLidar"));
	L->ServerPort = LidarPorts[Index];
	L->HorizontalFOV = LidarHorizontalFov;
	L->VerticalFOV = LidarVerticalFov;
	L->HorizontalSamples = LidarColumns;
	L->Channels = LidarChannels;
	L->ScanRateHz = LidarRateHz;
	L->MaxRange = LidarMaxRange;
	// ROS axes (y left) -> Unreal's (y right): mirrored rotation (x, y, z, w) -> (-x, y, -z, w).
	const FVector H = LidarRpy * (UE_DOUBLE_PI / 360.0);
	const double Cr = FMath::Cos(H.X), Sr = FMath::Sin(H.X), Cp = FMath::Cos(H.Y), Sp = FMath::Sin(H.Y),
	             Cy = FMath::Cos(H.Z), Sy = FMath::Sin(H.Z);
	const FQuat Q(Sr * Cp * Cy - Cr * Sp * Sy, Cr * Sp * Cy + Sr * Cp * Sy, Cr * Cp * Sy - Sr * Sp * Cy, Cr * Cp * Cy + Sr * Sp * Sy);
	L->SetupAttachment(Torso);
	L->SetRelativeLocationAndRotation(FVector(LidarXyz.X, -LidarXyz.Y, LidarXyz.Z) * 100.0, FQuat(-Q.X, Q.Y, -Q.Z, Q.W));
	L->RegisterComponent();
	Robot->AddInstanceComponent(L);
}

void AMareHumanoids::Step(int64 NowNs)
{
	UMjPhysicsEngine* E = Manager->PhysicsEngine;
	FScopeLock Lock(&E->CallbackMutex);
	mjModel* M = E->GetModel();
	mjData* D = E->GetData();
	FitWorldTree(M);                    // URLab's idle loop may have moved a terrain patch since the last frame
	int64 Steps = FMath::DivideAndRoundNearest(NowNs - StateNs, StepNs);
	if (Steps > 1000)
	{
		UE_LOG(LogMareHumanoid, Warning, TEXT("The simulation clock jumped %.1f s; not stepped"), (NowNs - StateNs) * 1e-9);
		StateNs = NowNs;
		Steps = 0;
	}
	for (int64 S = 0; S < Steps; ++S, ++Tick50)
	{
		const bool bControl = Tick50 % PolicySteps == 0;
		if (bControl)
		{
			mj_kinematics(M, D);           // mj_step leaves the poses one step behind qpos
			if (ControlRecord)
			{
				double T = StateNs * 1e-9;
				*ControlRecord << T;
			}
		}
		for (const TSharedPtr<FMareHumanoid>& B : Bots)
		{
			if (bControl)
			{
				const bool bLive = B->bConnected && (NowNs - B->CmdNs) * 1e-9 < CommandTimeout;
				const bool bStood = B->Mode == 1;
				B->Control(M, D, *Policy, bLive ? B->CmdV : 0.0, bLive ? B->CmdW : 0.0);
				if (bStood != (B->Mode == 1))
					UE_LOG(LogMareHumanoid, Log, TEXT("%s: stand mode %s at %.2f s, command %.2f %.2f"), *B->Name, bStood ? TEXT("off") : TEXT("on"), StateNs * 1e-9, B->RawV, B->RawW);
				if (ControlRecord)
					B->WriteControl(*ControlRecord);
			}
			for (int32 J = 0; J < NJ; ++J)
				D->ctrl[B->Act[J]] = B->Target[J];   // URLab's idle loop overwrites ctrl between frames
		}
		mj_step(M, D);
		for (const TSharedPtr<FMareHumanoid>& B : Bots)
		{
			// The sensors belong to the state before the step: time StateNs.
			for (int32 I = 0; I < 3; ++I)
			{
				B->AccSum[I] += D->sensordata[B->Acc + I];
				B->GyroSum[I] += D->sensordata[B->Gyro + I];
			}
			if (B->ImuCount++ == 0)
				B->ImuFirstNs = StateNs;
			if (B->ImuCount == ImuSubsteps)
			{
				FImuSample& X = B->Imu.AddDefaulted_GetRef();
				X.StampNs = (B->ImuFirstNs + StateNs) / 2;
				for (int32 I = 0; I < 3; ++I)
				{
					X.Acc[I] = B->AccSum[I] / ImuSubsteps;
					X.Gyro[I] = B->GyroSum[I] / ImuSubsteps;
					B->AccSum[I] = B->GyroSum[I] = 0.0;
				}
				B->ImuCount = 0;
			}
		}
		StateNs += StepNs;
	}
	mj_kinematics(M, D);
	mj_comPos(M, D);
	mj_comVel(M, D);
	E->PushRenderState();
	if (ControlRecord && Frames % 300 == 0)
		ControlRecord->Flush();
	if (Record)
	{
		double T = StateNs * 1e-9;
		*Record << T;
		for (const TSharedPtr<FMareHumanoid>& B : Bots)
		{
			Record->Serialize(D->qpos + B->RootQ, 7 * sizeof(mjtNum));
			for (int32 J = 0; J < NJ; ++J)
				Record->Serialize(D->qpos + B->Q[J], sizeof(mjtNum));
		}
		if (Frames % 300 == 0)
			Record->Flush();
	}
	++Frames;

	for (const TSharedPtr<FMareHumanoid>& B : Bots)
	{
		FStateHeader H;
		FMemory::Memcpy(H.Magic, "H1ST", 4);
		H.Version = 1;
		H.StampNs = StateNs;
		mjtNum V[6];
		mj_objectVelocity(M, D, mjOBJ_XBODY, B->Torso, V, 1);
		for (int32 I = 0; I < 3; ++I)
		{
			H.Pos[I] = D->xpos[3 * B->Torso + I];
			H.Omega[I] = V[I];
			H.Vel[I] = V[3 + I];
		}
		for (int32 I = 0; I < 4; ++I)
			H.Quat[I] = D->xquat[4 * B->Torso + I];
		const mjtNum* P = D->xpos + 3 * B->Pelvis;
		H.PelvisHeight = P[2] - B->GroundZ(M, P[0], P[1]);
		H.Tilt = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(D->xmat[9 * B->Pelvis + 8], -1.0, 1.0)));
		if (!B->bFallen && (H.Tilt > 50.f || H.PelvisHeight < 0.6f))
		{
			B->bFallen = true;
			UE_LOG(LogMareHumanoid, Warning, TEXT("%s FELL: tilt %.0f deg, pelvis %.2f m above the ground at (%.1f, %.1f)"),
				*B->Name, H.Tilt, H.PelvisHeight, P[0], P[1]);
		}
		H.Fallen = B->bFallen;
		H.NumImu = B->Imu.Num();
		B->Send(H);
	}
}

void AMareHumanoids::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (!bBound)
	{
		if (Bind())
		{
			// URLab's thread walks the robots' components under this lock (its state snapshots).
			FScopeLock Lock(&Manager->PhysicsEngine->CallbackMutex);
			for (int32 R = 0; R < Bots.Num(); ++R)
				AddLidar(R);
		}
		return;
	}
	if (!Manager.IsValid() || !Manager->IsInitialized())
		return;
	const int64 NowNs = FCString::Atoi64(*UGncSimTimeLibrary::GetSimTimeNsString(this));
	for (const TSharedPtr<FMareHumanoid>& B : Bots)
		B->Poll(NowNs);
	Step(NowNs);
}
