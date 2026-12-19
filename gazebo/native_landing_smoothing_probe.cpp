// Offline PX4 PositionSmoothing experiment. No vehicle, network or sensor I/O.
#include <motion_planning/PositionSmoothing.hpp>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <initializer_list>

int main(int argc, char **argv)
{
	if (argc != 5) { return 2; }
	const float vx = strtof(argv[1], nullptr);
	const float vy = strtof(argv[2], nullptr);
	const float descent = strtof(argv[3], nullptr);
	const bool brake = strcmp(argv[4], "brake") == 0;
	if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(descent)
	    || fabsf(vx) > .2f || fabsf(vy) > .2f || descent < 0.f || descent > 1.5f
	    || (!brake && strcmp(argv[4], "return") != 0)) { return 2; }
	PositionSmoothing smoothing;
	smoothing.setMaxAccelerationXY(3.f);
	smoothing.setMaxAccelerationZ(3.f);
	smoothing.setMaxVelocityXY(12.f);
	smoothing.setMaxVelocityZ(1.5f);
	smoothing.setMaxJerk(4.f);
	smoothing.setMaxAllowedHorizontalError(2.f);
	smoothing.setVerticalAcceptanceRadius(.8f);
	smoothing.setCruiseSpeed(5.f);
	smoothing.setHorizontalTrajectoryGain(.5f);
	smoothing.setTargetAcceptanceRadius(10.f);
	smoothing.reset(Vector3f(0.f, 0.f, 0.f), Vector3f(vx, vy, 0.f), Vector3f(0.f, 0.f, 0.f));
	const Vector3f waypoint(brake ? NAN : 0.f, brake ? NAN : 0.f, NAN);
	const Vector3f waypoints[3] = {waypoint, waypoint, waypoint};
	const Vector3f feedforward(brake ? 0.f : NAN, brake ? 0.f : NAN, descent);
	Vector3f position(0.f, 0.f, 0.f);
	printf("time_s,x,y,z,vx,vy,vz,ax,ay,az,jx,jy,jz,ux,uy,uz\n");
	printf("0,0,0,0,%.9g,%.9g,0,0,0,0,0,0,0,0,0,%.9g\n",
	       static_cast<double>(vx), static_cast<double>(vy), static_cast<double>(descent));
	for (int i = 1; i <= 1000; ++i) {
		PositionSmoothing::PositionSmoothingSetpoints out{};
		smoothing.generateSetpoints(position, waypoints, feedforward, .004f, false, out);
		printf("%.9g", static_cast<double>(i) * .004);
		for (const auto &vector : {out.position, out.velocity, out.acceleration, out.jerk, out.unsmoothed_velocity}) {
			for (int axis = 0; axis < 3; ++axis) { printf(",%.9g", static_cast<double>(vector(axis))); }
		}
		printf("\n");
		// Ideal tracking isolates the generator. This is not a vehicle simulation.
		position = out.position;
	}
	return 0;
}
