// vio_online_td property checks on the ABS_QR linearization (td = variable 0 of the order map), assert-based:
//  1. td Jacobian vs central finite differences of the QR-reduced residual (exact: the residual is linear in td);
//  2. get_dense_H_b (block-sparse td row and pose blocks) equals Q2Jp^T [Q2Jp Q2r] built from the dense rows;
//  3. bookkeeping: at td = 0 the pose part of H, b equals the problem without td (all indices shifted by one), and
//     observations without a velocity leave the td column zero.
// Setup follows get_vo_estimator in test_linearization.cpp. Plain main (no gtest): exits 1 on the first failed check.
#include <basalt/linearization/linearization_base.hpp>

#include <cstdio>
#include <cstdlib>

using Scalar = double;
using MatX = Eigen::MatrixXd;
using VecX = Eigen::VectorXd;
static constexpr int POSE_SIZE = 6;

#define CHECK(c)                                                    \
  do {                                                              \
    if (!(c)) {                                                     \
      std::fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); \
      std::exit(1);                                                 \
    }                                                               \
  } while (0)

static void make_problem(int num_frames, basalt::BundleAdjustmentBase<Scalar>& est, Scalar vel_scale) {
  est.huber_thresh = 0.5;
  est.obs_std_dev = 2.0;
  for (int c = 0; c < 2; c++) est.calib.T_i_c.emplace_back(Sophus::se3_expd(Sophus::Vector6d::Random() / 100));
  basalt::GenericCamera<Scalar> cam;
  cam.variant = basalt::KannalaBrandtCamera4<Scalar>::getTestProjections()[0];
  est.calib.intrinsics.emplace_back(cam);
  est.calib.intrinsics.emplace_back(cam);

  Eigen::MatrixXd points_3d = Eigen::MatrixXd::Random(3, num_frames * 10);
  points_3d.row(2).array() += 5.0;
  for (int i = 0; i < num_frames; i++) {
    Sophus::SE3d T_w_i(Sophus::SO3d::exp(Eigen::Vector3d::Random() / 100), Eigen::Vector3d(i * 0.1, 0, 0));
    est.frame_poses[i] = basalt::PoseStateWithLin(i, T_w_i, false);
    for (int j = 0; j < 10; j++) {
      const int kp_idx = 10 * i + j;
      const Eigen::Vector3d p3d = points_3d.col(kp_idx);
      const Eigen::Vector3d p3d_cam = est.calib.T_i_c[0].inverse() * T_w_i.inverse() * p3d;
      basalt::Landmark<Scalar> kpt;
      kpt.direction = basalt::StereographicParam<Scalar>::project(p3d_cam.homogeneous());
      kpt.inv_dist = 1.0 / p3d_cam.norm();
      kpt.host_kf_id = basalt::TimeCamId(i, 0);
      est.lmdb.addLandmark(kp_idx, kpt);
      for (const auto& [frame_id, frame_pose] : est.frame_poses)
        for (int c = 0; c < 2; c++) {
          basalt::TimeCamId tcid(frame_id, c);
          Eigen::Vector2d p2d;
          cam.project(est.calib.T_i_c[c].inverse() * frame_pose.getPose().inverse() * p3d, p2d);
          basalt::KeypointObservation<Scalar> ko;
          ko.kpt_id = kp_idx;
          ko.pos = p2d + Eigen::Vector2d::Random() / 100;
          est.lmdb.addObservation(tcid, ko);
          est.lmdb.getLandmark(kp_idx).obs_vel[tcid] = vel_scale * Eigen::Vector2d::Random();  // px/ms
        }
    }
  }
}

static basalt::AbsOrderMap order(int num_frames, size_t td_size) {
  basalt::AbsOrderMap aom;
  aom.total_size = td_size;
  for (int i = 0; i < num_frames; i++) {
    aom.abs_order_map[i] = std::make_pair(aom.total_size, POSE_SIZE);
    aom.total_size += POSE_SIZE;
  }
  return aom;
}

struct Lin {
  MatX Q2Jp, H;
  VecX Q2r, b;
};

static Lin linearize(basalt::BundleAdjustmentBase<Scalar>& est, const basalt::AbsOrderMap& aom, const Scalar* td) {
  typename basalt::LinearizationBase<Scalar, POSE_SIZE>::Options options;
  options.lb_options.huber_parameter = est.huber_thresh;
  options.lb_options.obs_std_dev = est.obs_std_dev;
  options.lb_options.td_ms = td;
  est.td_size = td ? 1 : 0;
  options.linearization_type = basalt::LinearizationType::ABS_QR;
  auto l = basalt::LinearizationBase<Scalar, POSE_SIZE>::create(&est, aom, options);
  l->linearizeProblem();
  l->performQR();
  Lin r;
  l->get_dense_Q2Jp_Q2r(r.Q2Jp, r.Q2r);
  l->get_dense_H_b(r.H, r.b);
  return r;
}

int main() {
  constexpr int N = 6;
  std::srand(7);
  basalt::BundleAdjustmentBase<Scalar> est;
  make_problem(N, est, 0.05);
  const auto aom = order(N, 1);

  for (const Scalar td0 : {0.0, 0.3, -2.0}) {
    Scalar td = td0;
    const Lin L = linearize(est, aom, &td);
    // 1. Jacobian vs central differences
    const Scalar h = 1e-3;
    td = td0 + h;
    const Lin Lp = linearize(est, aom, &td);
    td = td0 - h;
    const Lin Lm = linearize(est, aom, &td);
    const VecX fd = (Lp.Q2r - Lm.Q2r) / (2 * h);
    std::printf("td %.1f: |J_td| %.3e  |fd - J_td| %.3e  pose cols vs td change %.3e\n", td0, L.Q2Jp.col(0).norm(),
                (fd - L.Q2Jp.col(0)).norm(), (Lp.Q2Jp - Lm.Q2Jp).norm());
    CHECK(L.Q2Jp.col(0).norm() > 1e-3);
    CHECK((fd - L.Q2Jp.col(0)).norm() < 1e-6 * L.Q2Jp.col(0).norm());
    CHECK((Lp.Q2Jp - Lm.Q2Jp).norm() < 1e-9);
    // 2. block-sparse dense H, b vs the dense rows
    const MatX H_ref = L.Q2Jp.transpose() * L.Q2Jp;
    const VecX b_ref = L.Q2Jp.transpose() * L.Q2r;
    std::printf("        |H - Q2Jp'Q2Jp| %.3e  |b - Q2Jp'Q2r| %.3e\n", (L.H - H_ref).norm(), (L.b - b_ref).norm());
    CHECK((L.H - H_ref).norm() < 1e-9 * H_ref.norm());
    CHECK((L.b - b_ref).norm() < 1e-9 * (1 + b_ref.norm()));
  }

  // 3. bookkeeping: td = 0 leaves the pose problem unchanged, indices shifted by one
  Scalar td = 0;
  const Lin on = linearize(est, aom, &td);
  const Lin off = linearize(est, order(N, 0), nullptr);
  std::printf("shift: |H_on[1:,1:] - H_off| %.3e  |b_on[1:] - b_off| %.3e\n",
              (on.H.bottomRightCorner(6 * N, 6 * N) - off.H).norm(), (on.b.tail(6 * N) - off.b).norm());
  CHECK((on.H.bottomRightCorner(6 * N, 6 * N) - off.H).norm() < 1e-9 * off.H.norm());
  CHECK((on.b.tail(6 * N) - off.b).norm() < 1e-9 * (1 + off.b.norm()));

  for (const auto& [id, lm] : est.lmdb.getLandmarks()) est.lmdb.getLandmark(id).obs_vel.clear();  // velocities unknown
  td = 1.5;
  const Lin novel = linearize(est, aom, &td);
  std::printf("no velocity: |J_td| %.3e  |b_pose - off| %.3e\n", novel.Q2Jp.col(0).norm(),
              (novel.b.tail(6 * N) - off.b).norm());
  CHECK(novel.Q2Jp.col(0).norm() == 0);
  CHECK((novel.b.tail(6 * N) - off.b).norm() < 1e-9 * (1 + off.b.norm()));
  std::printf("td linearization checks: PASS\n");
}
