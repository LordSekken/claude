// The AI racing line of a track (written by Drift Lab's AC exporter as Tracks/<map>/racing_line.json):
// where the car spawns/resets and the target speed along the lap. Read once at load, queried per frame
// with a short local search. Positions are DriftCore frame (metres).
#pragma once

#include "CoreMinimal.h"
#include "drift/Math.h"

class FDriftRacingLine
{
public:
	/** False (silently) when the file is missing; one warning when it is there but unreadable. */
	bool Load(const FString& JsonPath);
	bool IsValid() const { return Pos.Num() >= 4; }

	int32 Num() const { return Pos.Num(); }
	bool IsClosed() const { return bClosed; }
	double Length() const { return LengthM; }

	/** Nearest point to P (DriftCore frame), searching the whole line. Distance in metres, XZ plane + height. */
	int32 Nearest(const drift::Vec3& P, double& OutDistance) const;
	/** Same, searching +-Window points around Hint (cheap, for every frame); falls back to the full search if far. */
	int32 Track(const drift::Vec3& P, int32 Hint, double& OutDistance) const;

	const drift::Vec3& PointAt(int32 I) const { return Pos[Wrap(I)]; }
	/** Unit direction of travel at point I (DriftCore frame). */
	drift::Vec3 DirectionAt(int32 I) const;
	/** Target speed in m/s at point I. */
	float SpeedAt(int32 I) const { return Speed[Wrap(I)]; }

private:
	int32 Wrap(int32 I) const;

	TArray<drift::Vec3> Pos;
	TArray<float> Speed;
	bool bClosed = false;
	double LengthM = 0.0;
};
