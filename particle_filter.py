import numpy as np

from utilities import normalize_angles, compose_pose

# Particle filter (Monte Carlo Localization). It replaces the EKF of the MTE544 labs.
# This file is only the algorithm; localization.py feeds it the odometry and the scans.
#
# The state is N weighted guesses ("particles") of the pose [x, y, theta] in the map frame.
# One filter cycle:
#   1. predict()   every particle moves by the odometry increment + noise (motion model)
#   2. update()    every particle is weighted by how well the scan fits the map there
#                  (measurement model)
#   3. resample()  when the weights are too uneven
#   4. get_states() the weighted mean pose
class particle_filter:


    def __init__(self, map_utilities, num_particles=500, init_pose=None, init_std=[0.20, 0.20, 0.15],
                 alpha_trans=0.10, alpha_rot=0.10, alpha_rot_to_trans=0.02, alpha_trans_to_rot=0.05,
                 z_hit=0.90, z_rand=0.10, likelihood_power=1.0, obstacle_log_penalty=10.0,
                 resample_neff_ratio=0.5, random_particle_ratio=0.0,
                 global_candidates=200000, free_clearance=0.125):

        self.map=map_utilities
        self.likelihood=self.map.make_likelihood_field()
        self.occupancy=self.map.getOccupancy().astype(float)
        self.N=int(num_particles)
        self.rng=np.random.default_rng()

        # motion model noise: the std grows with how far the robot moved in the step
        #   sigma_xy    = alpha_trans * |d_xy|  + alpha_rot_to_trans * |d_theta|
        #   sigma_theta = alpha_rot * |d_theta| + alpha_trans_to_rot * |d_xy|
        self.alpha_trans=alpha_trans
        self.alpha_rot=alpha_rot
        self.alpha_rot_to_trans=alpha_rot_to_trans
        self.alpha_trans_to_rot=alpha_trans_to_rot

        # measurement model: mixture of the likelihood field (z_hit) and random returns (z_rand)
        self.z_hit=z_hit
        self.z_rand=z_rand
        self.likelihood_power=likelihood_power
        self.obstacle_log_penalty=obstacle_log_penalty

        self.resample_neff_ratio=resample_neff_ratio
        self.random_particle_ratio=random_particle_ratio
        self.global_candidates=int(global_candidates)
        self.init_std=np.array(init_std, dtype=float)

        # random particles are only drawn where the robot body fits
        self.free_x, self.free_y = self.map.free_cells_positions(clearance=free_clearance)

        self.particles=np.zeros((self.N, 3))
        self.weights=np.full(self.N, 1.0 / self.N)

        # init_pose None -> the start pose is unknown (global localization)
        if init_pose is None:
            self.init_global()
        else:
            self.init_gaussian(np.array(init_pose, dtype=float), self.init_std)


    # particles spread around a known pose (also used by the RViz "2D Pose Estimate")
    def init_gaussian(self, mean, std):
        self.particles=mean + self.rng.normal(0.0, 1.0, (self.N, 3)) * std
        self.particles[:, 2]=normalize_angles(self.particles[:, 2])
        self.weights[:]=1.0 / self.N
        self.estimate=mean.copy()
        self.global_pending=False


    # n poses spread uniformly over the free space, with random headings
    def random_poses(self, n):
        idx=self.rng.integers(0, len(self.free_x), n)
        jitter=self.rng.uniform(-0.5, 0.5, (n, 2)) * self.map.res
        return np.column_stack([self.free_x[idx] + jitter[:, 0], self.free_y[idx] + jitter[:, 1],
                                self.rng.uniform(-np.pi, np.pi, n)])


    # Unknown start pose. N random particles would almost never include one close to the
    # true pose, and the first update would collapse the cloud onto the best WRONG guess.
    # So the particles are uniform for now, and init_global_from_scan() refines them
    # with the first scan.
    def init_global(self):
        self.particles=self.random_poses(self.N)
        self.weights[:]=1.0 / self.N
        self.estimate=self.mean_pose()
        self.global_pending=True


    # Score many random poses against one scan (a brute-force scan match) and draw the
    # N particles from them, in proportion to their likelihood
    def init_global_from_scan(self, beams):
        candidates=self.random_poses(self.global_candidates)
        log_p=np.concatenate([self.measurement_model(candidates[i:i + 20000], beams)
                              for i in range(0, len(candidates), 20000)])

        w=np.exp(log_p - np.max(log_p))
        w/=np.sum(w)
        positions=(self.rng.uniform() + np.arange(self.N)) / self.N
        idx=np.minimum(np.searchsorted(np.cumsum(w), positions), len(candidates) - 1)

        self.particles=candidates[idx]
        self.weights[:]=1.0 / self.N
        self.estimate=self.mean_pose()
        self.global_pending=False
        return candidates[np.argmax(log_p)]


    # delta = [dx, dy, dtheta]: the odometry increment since the last cycle, in the robot frame
    def predict(self, delta):
        self.particles=self.motion_model(self.particles, delta)


    # Every particle moves by delta plus noise. The robot is holonomic: a sideways motion
    # dy is as valid as a forward motion dx.
    def motion_model(self, particles, delta):
        d_xy=np.hypot(delta[0], delta[1])
        d_th=abs(delta[2])

        sigma_xy=self.alpha_trans * d_xy + self.alpha_rot_to_trans * d_th
        sigma_th=self.alpha_rot * d_th + self.alpha_trans_to_rot * d_xy

        noisy_delta=delta + self.rng.normal(0.0, 1.0, (len(particles), 3)) * np.array([sigma_xy, sigma_xy, sigma_th])
        return compose_pose(particles, noisy_delta)


    # beams = (M, 2) beam end points in the ROBOT frame (from localiztion.py)
    def update(self, beams):
        log_w=np.log(self.weights + 1e-300) + self.measurement_model(self.particles, beams)

        # normalize in log space: the likelihoods are far too small for plain floats
        log_w-=np.max(log_w)
        w=np.exp(log_w)
        self.weights=w / np.sum(w)


    # log p(scan | pose) for every pose (N, 3)
    def measurement_model(self, poses, beams):

        # place every beam end point in the map as if the robot were at each pose -> (N, M)
        x, y, th = poses[:, 0:1], poses[:, 1:2], poses[:, 2:3]
        c, s = np.cos(th), np.sin(th)
        wx=x + c * beams[:, 0] - s * beams[:, 1]
        wy=y + s * beams[:, 0] + c * beams[:, 1]

        # likelihood field: 1 on a wall, -> 0 far from walls.
        #   p(z | pose) = prod_b ( z_hit * LF(end point b) + z_rand ), computed as a sum of logs
        lf=self.map.lookup(self.likelihood, wx, wy, outside=0.0)
        log_p=np.sum(np.log(self.z_hit * lf + self.z_rand), axis=1)

        # Neighbouring beams are not independent, so the product over the beams is far
        # too confident. likelihood_power < 1 flattens it (more hypotheses stay alive).
        log_p*=self.likelihood_power

        # A particle inside an obstacle is (almost) impossible. The penalty is finite on
        # purpose: when the robot bumps a wall, the odometry keeps "moving" and pushes the
        # particles near the true pose into the wall. With -inf they would all die and the
        # estimate would jump to some random particle elsewhere.
        log_p[~self.inside_free(poses[:, 0], poses[:, 1])]-=self.obstacle_log_penalty
        return log_p


    def inside_free(self, xs, ys):
        occ=self.map.lookup(self.occupancy, xs, ys, outside=1.0)
        return occ < 0.5


    # effective sample size: N when all the weights are equal, 1 when one particle has them all
    def n_eff(self):
        return 1.0 / np.sum(self.weights ** 2)


    # Low-variance (systematic) resampling, only when the weights are too uneven
    def resample(self):
        if self.n_eff() >= self.resample_neff_ratio * self.N:
            return False

        # optionally re-inject random particles (recovery from a "kidnapped" robot)
        n_random=int(self.random_particle_ratio * self.N)
        n_keep=self.N - n_random

        positions=(self.rng.uniform() + np.arange(n_keep)) / n_keep
        idx=np.minimum(np.searchsorted(np.cumsum(self.weights), positions), self.N - 1)
        new=self.particles[idx]
        if n_random > 0:
            new=np.vstack([new, self.random_poses(n_random)])

        self.particles=new
        self.weights=np.full(self.N, 1.0 / self.N)
        return True


    # weighted mean of x and y, circular mean of theta
    def mean_pose(self):
        w=self.weights
        x=np.sum(w * self.particles[:, 0])
        y=np.sum(w * self.particles[:, 1])
        th=np.arctan2(np.sum(w * np.sin(self.particles[:, 2])),
                      np.sum(w * np.cos(self.particles[:, 2])))
        return np.array([x, y, th])
        

    # the estimate, to call after predict / update / resample
    def get_states(self):
        self.estimate=self.mean_pose()
        return self.estimate


# LaserScan ranges -> (M, 2) beam end points in the ROBOT frame, using num_beams beams spread
# evenly over the valid returns. lidar_pose = [x, y, yaw] of the lidar in base_link.
def scan_to_beams(ranges, angle_min, angle_increment, range_min, range_max,
                  num_beams=60, max_range=7.5, lidar_pose=[0.0, 0.0, 0.0]):

    ranges=np.asarray(ranges, dtype=float)
    angles=angle_min + np.arange(len(ranges)) * angle_increment
    valid=np.isfinite(ranges) & (ranges > range_min) & (ranges < min(range_max, max_range))

    idx=np.nonzero(valid)[0]
    if len(idx) == 0:
        return None
    idx=idx[np.linspace(0, len(idx) - 1, min(num_beams, len(idx))).astype(int)]

    pts_lidar=np.column_stack([ranges[idx] * np.cos(angles[idx]),
                               ranges[idx] * np.sin(angles[idx]),
                               np.zeros(len(idx))])
    # lidar frame -> robot frame
    return compose_pose(np.array(lidar_pose, dtype=float)[None, :], pts_lidar)[:, :2]
