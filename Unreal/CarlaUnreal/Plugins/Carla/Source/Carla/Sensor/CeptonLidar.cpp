// Copyright (c) 2025 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Sensor/CeptonLidar.h"
#include "Carla.h"
#include "Carla/Actor/ActorBlueprintFunctionLibrary.h"

#include <util/disable-ue4-macros.h>
#include "carla/geom/Math.h"
#include "carla/ros2/ROS2.h"
#include "carla/geom/Location.h"
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "DrawDebugHelpers.h"
#include "Engine/CollisionProfile.h"
#include "Kismet/KismetMathLibrary.h"
#include "PhysicsEngine/PhysicsObjectExternalInterface.h"
#include "Async/ParallelFor.h"
#include <util/ue-header-guard-end.h>

#include <cmath>

FActorDefinition ACeptonLidar::GetSensorDefinition()
{
  auto Def = UActorBlueprintFunctionLibrary::MakeLidarDefinition(TEXT("cepton"));
  Def.Attributes.Emplace(TEXT("channels"), EActorAttributeType::Int, FString::FromInt(n_h * n_v));
  return Def;
}


ACeptonLidar::ACeptonLidar(const FObjectInitializer& ObjectInitializer)
  : Super(ObjectInitializer) {

  RandomEngine = CreateDefaultSubobject<URandomEngine>(TEXT("RandomEngine"));
  SetSeed(Description.RandomSeed);
}

void ACeptonLidar::Set(const FActorDescription &ActorDescription)
{
  ASensor::Set(ActorDescription);
  FLidarDescription LidarDescription;
  UActorBlueprintFunctionLibrary::SetLidar(ActorDescription, LidarDescription);
  Set(LidarDescription);
}

void ACeptonLidar::Set(const FLidarDescription &LidarDescription)
{
  Description = LidarDescription;
  LidarData = FLidarData(Description.Channels);
  CreateLasers();
  PointsPerChannel.resize(Description.Channels);

  // Compute drop off model parameters
  DropOffBeta = 1.0f - Description.DropOffAtZeroIntensity;
  DropOffAlpha = Description.DropOffAtZeroIntensity / Description.DropOffIntensityLimit;
  DropOffGenActive = Description.DropOffGenRate > std::numeric_limits<float>::epsilon();
}

void ACeptonLidar::SimulateLidar(float)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(ACeptonLidar::SimulateLidar);
  const uint32 ChannelCount = Description.Channels;
  const uint32 PointsToScanWithOneLaser = numPoints;

  if (PointsToScanWithOneLaser <= 0)
  {
    UE_LOG(
        LogCarla,
        Warning,
        TEXT("%s: no points requested this frame, try increasing the number of points per second."),
        *GetName());
    return;
  }

  check(ChannelCount == n_h * n_v);

  ResetRecordedHits(ChannelCount, PointsToScanWithOneLaser);
  PreprocessRays(ChannelCount, PointsToScanWithOneLaser);

  auto LockedPhysObject = FPhysicsObjectExternalInterface::LockRead(GetWorld()->GetPhysicsScene());
  {
    TRACE_CPUPROFILER_EVENT_SCOPE(ParallelFor);
    ParallelFor(ChannelCount, [&](int32 idxChannel) {
      TRACE_CPUPROFILER_EVENT_SCOPE(ParallelForTask);

      int HIndex = idxChannel % n_h;
      int VIndex = FMath::FloorToInt((float)(idxChannel / n_h));

      float x = (-0.5f + 1.0f / (2.0f * n_h) + HIndex / (float)n_h) * Description.HFOV; // -0.5 to 0.5, scale HFOV for global angle
      float y = (-0.5f + 1.0f / (2.0f * n_v) + VIndex/ (float) n_v) * Description.VFOV;

      FCollisionQueryParams TraceParams = FCollisionQueryParams(FName(TEXT("Laser_Trace")), true, this);
      TraceParams.bTraceComplex = true;
      TraceParams.bReturnPhysicalMaterial = false;

      AActor* Ego = GetAttachParentActor();
      if (!Ego)
        Ego = GetOwner();

      TraceParams.AddIgnoredActor(Ego);

      for (auto idxPtsOneLaser = 0u; idxPtsOneLaser < PointsToScanWithOneLaser; ++idxPtsOneLaser) {
        FHitResult HitResult;
        float t = (float)idxPtsOneLaser/(float)numPoints*0.06f;

        float HAngle = -overlap_multiplier * 0.5f * FMath::Cos(10.0f * PI * n_x * t + k * PI / 4.0f) * (Description.HFOV / n_h); // scale 0.5 since Lissajous is -1 to 1, scale HFOV/(# horz grids) for single grid angle
        float VAngle = overlap_multiplier * 0.5f * FMath::Cos(10.0f * PI * n_y * t + k * PI / 4.0f) * (Description.VFOV / n_v);

        const float HorizAngle = x + HAngle;
        const float VertAngle = -(y + VAngle);
        const bool PreprocessResult = RayPreprocessCondition[idxChannel][idxPtsOneLaser];

        if (PreprocessResult && ShootLaser(VertAngle, HorizAngle, HitResult, TraceParams)) {
          WritePointAsync(idxChannel, HitResult);
        }
      };
    });
  }
  LockedPhysObject.Release();

  FTransform ActorTransf = GetTransform();
  ComputeAndSaveDetections(ActorTransf);
}

bool ACeptonLidar::ShootLaser(const float VerticalAngle, const float HorizontalAngle, FHitResult& HitResult, FCollisionQueryParams& TraceParams) const
{
  TRACE_CPUPROFILER_EVENT_SCOPE_STR(__FUNCTION__);

  FHitResult HitInfo(ForceInit);

  FTransform ActorTransf = GetTransform();
  FVector LidarBodyLoc = ActorTransf.GetLocation();
  FRotator LidarBodyRot = ActorTransf.Rotator();

  FRotator LaserRot (VerticalAngle, HorizontalAngle, 0);  // float InPitch, float InYaw, float InRoll
  FVector Dir = GetActorRotation().RotateVector(LaserRot.RotateVector(FVector::ForwardVector));

  FVector StartTrace = GetActorLocation() + Dir * Description.MinRange;
  FVector EndTrace = GetActorLocation() + Dir * Description.MaxRange;

  // FRotator ResultRot = UKismetMathLibrary::ComposeRotators(
  //   LaserRot,
  //   LidarBodyRot
  // );

  // FVector EndTrace = Range * UKismetMathLibrary::GetForwardVector(ResultRot) + LidarBodyLoc;
  
  GetWorld()->ParallelLineTraceSingleByChannel(
    HitInfo,
    StartTrace,
    EndTrace,
    ECC_GameTraceChannel2,
    TraceParams,
    FCollisionResponseParams::DefaultResponseParam
  );

  if (HitInfo.bBlockingHit) {
    HitResult = HitInfo;
    return true;
  } else {
    return false;
  }
}


void ACeptonLidar::PostPhysTick(UWorld *World, ELevelTick TickType, float DeltaTime)
{
  TRACE_CPUPROFILER_EVENT_SCOPE(ACeptonLidar::PostPhysTick);
  SimulateLidar(DeltaTime);

  auto DataStream = GetDataStream(*this);
  auto SensorTransform = DataStream.GetSensorTransform();

  {
    TRACE_CPUPROFILER_EVENT_SCOPE_STR("Send Stream");
    DataStream.SerializeAndSend(*this, LidarData, DataStream.PopBufferFromPool());
  }
  // ROS2
  #if defined(WITH_ROS2)
  auto ROS2 = carla::ros2::ROS2::GetInstance();
  if (ROS2->IsEnabled())
  {
    TRACE_CPUPROFILER_EVENT_SCOPE_STR("ROS2 Send");
    auto StreamId = carla::streaming::detail::token_type(GetToken()).get_stream_id();
    AActor* ParentActor = GetAttachParentActor();
    if (ParentActor)
    {
      FTransform LocalTransformRelativeToParent = GetActorTransform().GetRelativeTransform(ParentActor->GetActorTransform());
      ROS2->ProcessDataFromLidar(DataStream.GetSensorType(), StreamId, LocalTransformRelativeToParent, LidarData, this);
    }
    else
    {
      ROS2->ProcessDataFromLidar(DataStream.GetSensorType(), StreamId, SensorTransform, LidarData, this);
    }
  }
  #endif


}

float ACeptonLidar::ComputeIntensity(const FSemanticDetection& RawDetection) const
{
  const carla::geom::Location HitPoint = RawDetection.point;
  const float Distance = HitPoint.Length();

  const float AttenAtm = Description.AtmospAttenRate;
  const float AbsAtm = exp(-AttenAtm * Distance);

  const float IntRec = AbsAtm;

  return IntRec;
}

// Speed of light (m/s)
static constexpr double c_light = 299792458.0;

//==================================================================================================
// Integrand of Eq. (18)
//==================================================================================================
inline double fogIntegrand(double t,
                           double R,
                           double alpha,
                           double tauH,
                           double R0)
{
    // Compute R' = R - ct/2
    double Rp = R - 0.5 * c_light * t;

    // Visibility and unit-step conditions:
    // ξ(R')    = 1 only if R' > 0
    // U(R0 - R + ct/2) = 1 only if R0 - R + ct/2 > 0
    if (Rp <= 0.0) return 0.0;
    if ((R0 - R + 0.5 * c_light * t) <= 0.0) return 0.0;

    double sin2 = std::sin((M_PI * t) / (2.0 * tauH));
    sin2 = sin2 * sin2;

    // Exponential extinction: exp(-2 α (R - ct/2))
    double exponent = std::exp(-2.0 * alpha * Rp);

    // Full integrand
    return sin2 * exponent / (Rp * Rp);
}

//==================================================================================================
// Simpson's rule over t ∈ [0, 2τH]
//==================================================================================================
double simpsonFogIntegral(double R,
                          double alpha,
                          double tauH,
                          double R0,
                          int N = 200)       // N must be even; 200 gives stable results
{
    const double t0 = 0.0;
    const double t1 = 2.0 * tauH;
    const double h  = (t1 - t0) / N;

    double sum = fogIntegrand(t0, R, alpha, tauH, R0)
               + fogIntegrand(t1, R, alpha, tauH, R0);

    // Odd + even terms
    double odd  = 0.0;
    double even = 0.0;

    for (int k = 1; k < N; ++k) {
        double t = t0 + k * h;
        double fk = fogIntegrand(t, R, alpha, tauH, R0);
        if (k & 1) odd  += fk; else even += fk;
    }

    return (h / 3.0) * (sum + 4.0 * odd + 2.0 * even);
}

//==================================================================================================
// Compute soft fog backscatter for R = 0 → R0 in 0.1 m steps
// Returns vector of soft terms AND writes max(I(R)) & argmax.
//==================================================================================================
std::vector<double> computeFogSoftCurve(double R0,
                                        double CAP0,
                                        double beta,
                                        double alpha,
                                        double tauH,
                                        double &imax,
                                        double &R_at_imax)
{
    const double step = 0.1; // 10 cm
    const int steps = static_cast<int>(R0 / step) + 1;

    std::vector<double> soft(steps);

    imax = -1.0;
    R_at_imax = 0.0;

    for (int i = 0; i < steps; ++i) {
        double R = i * step;

        // Simpson integral I(R)
        double I = simpsonFogIntegral(R, alpha, tauH, R0);

        // Full soft return
        double Psoft = CAP0 * beta * I;
        soft[i] = Psoft;

        // Track maximum
        if (Psoft > imax) {
            imax = Psoft;
            R_at_imax = R;
        }
    }

    return soft;
}

ACeptonLidar::FDetection ACeptonLidar::ComputeDetection(const FHitResult& HitInfo, const FTransform& SensorTransf) const
{
  // FDetection Detection;
  // const FVector HitPoint = HitInfo.ImpactPoint;
  // Detection.point = SensorTransf.Inverse().TransformPosition(HitPoint);

  // const float Distance = Detection.point.Length();

  // const float AttenAtm = Description.AtmospAttenRate;
  // const float AbsAtm = exp(-AttenAtm * Distance);

  // const float IntRec = AbsAtm;

  // Detection.intensity = IntRec;

  FDetection Detection;
  const FVector HitPoint = HitInfo.ImpactPoint;
  Detection.point = SensorTransf.Inverse().TransformPosition(HitPoint);
  auto Weather = GetEpisode().GetWeather()->GetCurrentWeather();

  float MOR = 1000 / (Weather.FogDensity * 0.05 + 1);
  float beta = 0.046f / MOR;
  // float beta = 0.046 / 50.0;// Weather.FogDistance; // Use distance at which fog begins for MOR (meteorological optical range)
  float beta_0 = 3e-7; 
  float tau_h = 20*1e-9;
  float Distance = Detection.point.Length() / 100.0; // convert to meters

  float AttenAtm = Description.AtmospAttenRate;
  float AbsAtm = exp(-AttenAtm * Distance * 100.0);
  float i = AbsAtm;
  // float CAP0 = i * pow(Distance, 2)/beta_0;
  float CAP0 = 1.0 * pow(Distance, 2)/beta_0;
  // float CAP0 = 1.0 * Distance /beta_0;
  float alpha = 3.912f / MOR;
  // float alpha = Weather.FogDensity / 1000.0;
  float i_hard = i * exp(- 2 * alpha * Distance);

  if (Weather.FogDensity == 0) {
    Detection.intensity = i;
    return Detection;
  }

  // std::vector<float> IR;
  // for (float R = 0.1f; R < Distance; R += 0.1f) {
  //     float P = CAP0 * beta * 2.0f * tau_h * std::exp(-2.0f * alpha * Distance) / std::pow(R, 2);
  //     IR.push_back(P);
  // }

  // float i_tmp = 0.0f;
  // size_t R_tmp_index = 0;
  // if (!IR.empty()) {
  //     auto max_it = std::max_element(IR.begin(), IR.end());
  //     i_tmp = *max_it;
  //     R_tmp_index = std::distance(IR.begin(), max_it);
  // }

  double i_tmp, Rmax;
  auto softCurve = computeFogSoftCurve(Distance, CAP0, beta, alpha, tau_h, i_tmp, Rmax);

  float i_soft = CAP0 * beta * i_tmp;
  // float i_soft = i_tmp;
  if (i_soft > i_hard) {
    // float s = (R_tmp_index + 1) * 0.1f / Distance;
    float s = Rmax / Distance;
    float p = -1.0f + static_cast<float>(rand()) / RAND_MAX * 2.0f;
    float n = pow(2.0f, p);
    Detection.point.x *= s * n;
    Detection.point.y *= s * n;
    Detection.point.z *= s * n;
    i = i_soft;
    i = FMath::Clamp(i, 0.6f, 0.8f);
  } else {
    i = i_hard;
    i = FMath::Clamp(i, 0.0f, 1.0f);
  }

  Detection.intensity = i;

  return Detection;
}

// given fog parameters
// fog_density (float) - Fog concentration or thickness. It only affects the RGB camera sensor. Values range from 0 to 100.
// fog_distance (float - meters) - Fog start distance. Values range from 0 to infinite.

// alpha - attenuation coefficient, assumed constant
// have alpha = fog_density * k
// beta - backscattering coefficient, assumed constant
// beta_0 - differential reflectivity of target. if only diffuse surfaces is Gamma/pi, Gamma e (0, 1] - paper sets it to 0.05
// tau_h - half-power pulse width, typically 20-30 ns - estimate 10ns?

// assume backscatter peak (IR) is always at R_0

  void ACeptonLidar::PreprocessRays(uint32_t Channels, uint32_t MaxPointsPerChannel) {
    Super::PreprocessRays(Channels, MaxPointsPerChannel);

    for (auto ch = 0u; ch < Channels; ch++) {
      for (auto p = 0u; p < MaxPointsPerChannel; p++) {
        RayPreprocessCondition[ch][p] = !(DropOffGenActive && RandomEngine->GetUniformFloat() < Description.DropOffGenRate);
      }
    }
  }

  bool ACeptonLidar::PostprocessDetection(FDetection& Detection) const
  {
    if (Description.NoiseStdDev > std::numeric_limits<float>::epsilon()) {
      const auto ForwardVector = Detection.point.MakeUnitVector();
      const auto Noise = ForwardVector * RandomEngine->GetNormalDistribution(0.0f, Description.NoiseStdDev);
      Detection.point += Noise;
    }

    const float Intensity = Detection.intensity;
    if(Intensity > Description.DropOffIntensityLimit)
      return true;
    else
      return RandomEngine->GetUniformFloat() < DropOffAlpha * Intensity + DropOffBeta;
  }

  void ACeptonLidar::ComputeAndSaveDetections(const FTransform& SensorTransform) {
    for (auto idxChannel = 0u; idxChannel < Description.Channels; ++idxChannel)
      PointsPerChannel[idxChannel] = RecordedHits[idxChannel].size();

    LidarData.ResetMemory(PointsPerChannel);
#if WITH_EDITOR
    if(bSavingDataToDisk)
    {
      PointCloudResetMemory();
    }
#endif

    for (auto idxChannel = 0u; idxChannel < Description.Channels; ++idxChannel) {
      for (auto& hit : RecordedHits[idxChannel]) {
        FDetection Detection = ComputeDetection(hit, SensorTransform);
        if (PostprocessDetection(Detection))
        {
          LidarData.WritePointSync(Detection);
#if WITH_EDITOR
          if(bSavingDataToDisk)
          {
            PointCloudWritePointSync(Detection);
          }
#endif
        }
        else
          PointsPerChannel[idxChannel]--;
      }
    }

    LidarData.WriteChannelCount(PointsPerChannel);
  }

void ACeptonLidar::PointCloudResetMemory()
{
  PointCloudLidarData.Empty();
  PointCloudLidarData.Reserve(static_cast<uint32_t>(std::accumulate(PointsPerChannel.begin(), PointsPerChannel.end(), 0)) * 4);
}

void ACeptonLidar::PointCloudWritePointSync(const FDetection& Detection)
{
  PointCloudLidarData.Emplace(Detection.point.x);
  PointCloudLidarData.Emplace(Detection.point.y);
  PointCloudLidarData.Emplace(Detection.point.z);
  PointCloudLidarData.Emplace(Detection.intensity);
}
