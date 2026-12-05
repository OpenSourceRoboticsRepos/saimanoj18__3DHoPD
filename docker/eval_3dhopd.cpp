// Headless evaluation driver for 3DHoPD (replication add-on, not upstream code).
//
// For every scene/model pair of the bundled sample_data it runs exactly the
// upstream pipeline of src/3DHoPD.cpp (uniform keypoints 0.01 m, 3DHoPD with
// patch radius 0.06 m, LRF-position radius search + 15-bin HoPD NN matching,
// RANSAC rejection) but without the PCL visualizer, and additionally:
//   * builds PCL SHOT (352-D) and FPFH (33-D) descriptors on the SAME keypoints
//     with the SAME support radius as baselines (plain NN matching, kd-tree);
//   * when model and scene have the same number of points (the synthetic
//     Stanford "Scene*_0.1" sets: transformed + noisy copies of the model, same
//     point order) the ground-truth pose is estimated by Umeyama on the full
//     index-aligned clouds; a match is correct if ||T_gt * k_m - k_s|| < tau.
//     precision = correct / matches, recall = correct / matchable model keypoints
//     (model keypoints whose GT image has a scene keypoint within tau);
//   * reports descriptor computation time (CPU clock, both clouds) and the
//     RANSAC pose error w.r.t. ground truth.
//
// Usage: eval_3dhopd <sample_data dir> [tau=0.015]
#include <3DHoPD/3DHoPD.h>
#include <pcl/features/shot_omp.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/transformation_estimation_svd.h>
#include <pcl/common/transforms.h>
#include <cstdio>

struct Stats { std::string name; double t_desc; size_t n_matches; size_t n_correct; size_t n_matchable; size_t ransac_inliers; double rot_err_deg; double trans_err; bool has_gt; };

static double now_cpu() { return (double)clock() / CLOCKS_PER_SEC; }
static double now_wall() { struct timeval tv; gettimeofday(&tv, 0); return tv.tv_sec + 1e-6 * tv.tv_usec; }

static void pose_error(const Eigen::Matrix4f &A, const Eigen::Matrix4f &B, double &rot_deg, double &trans)
{
    Eigen::Matrix3f R = A.block<3,3>(0,0).transpose() * B.block<3,3>(0,0);
    double c = std::max(-1.0, std::min(1.0, (R.trace() - 1.0) / 2.0));
    rot_deg = std::acos(c) * 180.0 / M_PI;
    trans = (A.block<3,1>(0,3) - B.block<3,1>(0,3)).norm();
}

static void evaluate(const char *name, const pcl::PointCloud<PointXYZ> &km, const pcl::PointCloud<PointXYZ> &ks,
                     const pcl::Correspondences &corrs, bool has_gt, const Eigen::Matrix4f &Tgt, float tau,
                     size_t n_matchable, double t_desc, std::vector<Stats> &out)
{
    Stats s; s.name = name; s.t_desc = t_desc; s.n_matches = corrs.size(); s.n_correct = 0; s.n_matchable = n_matchable; s.has_gt = has_gt;
    s.rot_err_deg = s.trans_err = -1;
    if (has_gt)
        for (size_t i = 0; i < corrs.size(); i++) {
            Eigen::Vector4f p = Tgt * km[corrs[i].index_query].getVector4fMap();
            if ((p.head<3>() - ks[corrs[i].index_match].getVector3fMap()).norm() < tau) s.n_correct++;
        }
    pcl::CorrespondencesConstPtr cp = boost::make_shared<pcl::Correspondences>(corrs);
    pcl::Correspondences inl;
    pcl::registration::CorrespondenceRejectorSampleConsensus<PointXYZ> rej;
    rej.setInputSource(km.makeShared()); rej.setInputTarget(ks.makeShared());
    rej.setInlierThreshold(0.02); rej.setMaximumIterations(5000);
    rej.setInputCorrespondences(cp); rej.getCorrespondences(inl);
    s.ransac_inliers = inl.size();
    // getBestTransformation() is the minimal-sample hypothesis; refine by least squares (SVD) on all inliers
    if (has_gt && inl.size() >= 3) {
        Eigen::Matrix4f T;
        pcl::registration::TransformationEstimationSVD<PointXYZ, PointXYZ> est;
        est.estimateRigidTransformation(km, ks, inl, T);
        pose_error(Tgt, T, s.rot_err_deg, s.trans_err);
    }
    out.push_back(s);
}

template <typename DescT, int N>
static pcl::Correspondences nn_match(const pcl::PointCloud<DescT> &dm, const pcl::PointCloud<DescT> &ds,
                                     float (*get)(const DescT &, int))
{
    // brute-force-free NN via FLANN on an Eigen matrix (generic over descriptor types)
    std::vector<int> valid_s;
    std::vector<float> buf;
    for (size_t j = 0; j < ds.size(); j++) {
        bool ok = true; for (int k = 0; k < N; k++) if (!pcl_isfinite(get(ds[j], k))) ok = false;
        if (!ok) continue;
        valid_s.push_back(j); for (int k = 0; k < N; k++) buf.push_back(get(ds[j], k));
    }
    pcl::Correspondences c;
    if (valid_s.empty()) return c;
    flann::Matrix<float> data(&buf[0], valid_s.size(), N);
    flann::Index<flann::L2<float> > index(data, flann::KDTreeIndexParams(4));
    index.buildIndex();
    std::vector<float> q(N); std::vector<int> idx(1); std::vector<float> d(1);
    for (size_t i = 0; i < dm.size(); i++) {
        bool ok = true; for (int k = 0; k < N; k++) { q[k] = get(dm[i], k); if (!pcl_isfinite(q[k])) ok = false; }
        if (!ok) continue;
        flann::Matrix<float> qm(&q[0], 1, N), im_d(&d[0], 1, 1);
        flann::Matrix<int> im(&idx[0], 1, 1);
        index.knnSearch(qm, im, im_d, 1, flann::SearchParams(128));
        c.push_back(pcl::Correspondence(i, valid_s[idx[0]], d[0]));
    }
    return c;
}
static float get_shot(const pcl::SHOT352 &d, int k) { return d.descriptor[k]; }
static float get_fpfh(const pcl::FPFHSignature33 &d, int k) { return d.histogram[k]; }

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    std::string dir = argc > 1 ? argv[1] : "../sample_data";
    float tau = argc > 2 ? atof(argv[2]) : 0.015f;
    const char *pairs[][3] = {
        {"Scene0_0.1", "bun_zipper_0", "Stanford synthetic: Bunny"},
        {"Scene4_0.1", "happy_vrip_res3_0", "Stanford synthetic: Happy Buddha"},
        {"Scene6_0.1", "bun_zipper_0", "Stanford synthetic: Bunny (2)"},
        {"scene005_0", "mario000_0", "Kinect scene005: Mario"},
        {"scene005_0", "PeterRabbit001_0", "Kinect scene005: PeterRabbit"},
        {"scene005_0", "Doll018_0", "Kinect scene005: Doll"},
    };
    const float kp_leaf = 0.01f, R = 0.06f;
    int n_ok_pairs = 0, n_gt_pairs = 0, n_hopd_pose_ok = 0;
    std::vector<std::vector<Stats> > all;
    for (size_t p = 0; p < sizeof(pairs) / sizeof(pairs[0]); p++) {
        pcl::PointCloud<PointXYZ> scene, model;
        if (pcl::io::loadPCDFile<PointXYZ>(dir + "/" + pairs[p][0] + ".pcd", scene) < 0 ||
            pcl::io::loadPCDFile<PointXYZ>(dir + "/" + pairs[p][1] + ".pcd", model) < 0) { printf("[eval] cannot load pair %zu\n", p); continue; }
        printf("\n=== %s  (model %s: %zu pts, scene %s: %zu pts)\n", pairs[p][2], pairs[p][1], model.size(), pairs[p][0], scene.size());

        bool has_gt = scene.size() == model.size();
        Eigen::Matrix4f Tgt = Eigen::Matrix4f::Identity();
        if (has_gt) {
            pcl::registration::TransformationEstimationSVD<PointXYZ, PointXYZ> est;
            est.estimateRigidTransformation(model, scene, Tgt);
            double res = 0; pcl::PointCloud<PointXYZ> tm; pcl::transformPointCloud(model, tm, Tgt);
            for (size_t i = 0; i < tm.size(); i++) res += (tm[i].getVector3fMap() - scene[i].getVector3fMap()).norm();
            printf("[gt] index-aligned Umeyama fit, mean residual (noise) = %.5f m\n", res / tm.size());
            n_gt_pairs++;
        }

        // ---------------- 3DHoPD (upstream pipeline) ----------------
        threeDHoPD RP1, RP2;
        RP1.cloud = model; RP1.detect_uniform_keypoints_on_cloud(kp_leaf);
        RP2.cloud = scene; RP2.detect_uniform_keypoints_on_cloud(kp_leaf);
        printf("Keypoints on Model: %zu   Keypoints on Scene: %zu\n", RP1.cloud_keypoints.size(), RP2.cloud_keypoints.size());

        size_t n_matchable = 0;
        if (has_gt) {
            pcl::KdTreeFLANN<PointXYZ> kt; kt.setInputCloud(RP2.cloud_keypoints.makeShared());
            std::vector<int> ii(1); std::vector<float> dd(1);
            for (size_t i = 0; i < RP1.cloud_keypoints.size(); i++) {
                PointXYZ q; q.getVector4fMap() = Tgt * RP1.cloud_keypoints[i].getVector4fMap();
                if (kt.nearestKSearch(q, 1, ii, dd) > 0 && std::sqrt(dd[0]) < tau) n_matchable++;
            }
            printf("[gt] matchable model keypoints (GT image within tau=%.3f of a scene keypoint): %zu\n", tau, n_matchable);
        }

        std::vector<Stats> st;
        double c0 = now_cpu(), w0 = now_wall();
        RP1.kdtree.setInputCloud(RP1.cloud.makeShared());
        RP2.kdtree.setInputCloud(RP2.cloud.makeShared());
        RP1.JUST_REFERENCE_FRAME_descriptors(R);
        RP2.JUST_REFERENCE_FRAME_descriptors(R);
        double t_hopd = now_cpu() - c0, tw_hopd = now_wall() - w0;
        printf("Time taken for Feature Descriptor Extraction (3DHoPD): %.3f s CPU (%.3f s wall)\n", t_hopd, tw_hopd);

        pcl::Correspondences corrs;
        pcl::KdTreeFLANN<PointXYZ> kdtree_LRF; pcl::PointCloud<PointXYZ> pcd_LRF;
        for (size_t i = 0; i < RP2.cloud_LRF_descriptors.size(); i++) {
            PointXYZ pt; pt.x = RP2.cloud_LRF_descriptors[i].vector[0]; pt.y = RP2.cloud_LRF_descriptors[i].vector[1]; pt.z = RP2.cloud_LRF_descriptors[i].vector[2];
            pcd_LRF.push_back(pt);
        }
        double m0 = now_cpu();
        kdtree_LRF.setInputCloud(pcd_LRF.makeShared());
        for (size_t i = 0; i < RP1.cloud_LRF_descriptors.size(); i++) {
            PointXYZ sp; sp.x = RP1.cloud_LRF_descriptors[i].vector[0]; sp.y = RP1.cloud_LRF_descriptors[i].vector[1]; sp.z = RP1.cloud_LRF_descriptors[i].vector[2];
            if (!pcl_isfinite(sp.x)) continue;
            std::vector<int> nn; std::vector<float> nd;
            if (kdtree_LRF.radiusSearch(sp, 0.0075, nn, nd) > 0) {
                double best = 1e30; int bi = -1;
                for (size_t j = 0; j < nn.size(); j++) {
                    double d = 0;
                    for (int k = 0; k < 15; k++) { double e = RP1.cloud_distance_histogram_descriptors[i].vector[k] - RP2.cloud_distance_histogram_descriptors[nn[j]].vector[k]; d += e * e; }
                    if (d < best) { best = d; bi = nn[j]; }
                }
                corrs.push_back(pcl::Correspondence(RP1.patch_descriptor_indices[i], RP2.patch_descriptor_indices[bi], std::sqrt(best)));
            }
        }
        double t_match = now_cpu() - m0;
        printf("3DHoPD matching time: %.3f s, correspondences: %zu\n", t_match, corrs.size());
        evaluate("3DHoPD (15-D + 3-D LRF pos)", RP1.cloud_keypoints, RP2.cloud_keypoints, corrs, has_gt, Tgt, tau, n_matchable, t_hopd, st);

        // ---------------- baselines: SHOT and FPFH (PCL) ----------------
        pcl::PointCloud<pcl::Normal>::Ptr nm(new pcl::PointCloud<pcl::Normal>), ns(new pcl::PointCloud<pcl::Normal>);
        {
            pcl::NormalEstimationOMP<PointXYZ, pcl::Normal> ne; ne.setNumberOfThreads(1); ne.setKSearch(10);
            ne.setInputCloud(model.makeShared()); ne.compute(*nm);
            ne.setInputCloud(scene.makeShared()); ne.compute(*ns);
        }
        {   // SHOT (1 thread, timing excludes normals as SHOT only uses them for the LRF-free part)
            pcl::PointCloud<pcl::SHOT352> dm, ds;
            pcl::SHOTEstimationOMP<PointXYZ, pcl::Normal, pcl::SHOT352> se; se.setNumberOfThreads(1); se.setRadiusSearch(R);
            double s0 = now_cpu();
            se.setInputCloud(RP1.cloud_keypoints.makeShared()); se.setSearchSurface(model.makeShared()); se.setInputNormals(nm); se.compute(dm);
            se.setInputCloud(RP2.cloud_keypoints.makeShared()); se.setSearchSurface(scene.makeShared()); se.setInputNormals(ns); se.compute(ds);
            double t = now_cpu() - s0;
            printf("Time taken for Feature Descriptor Extraction (SHOT): %.3f s CPU\n", t);
            pcl::Correspondences c = nn_match<pcl::SHOT352, 352>(dm, ds, get_shot);
            evaluate("SHOT (352-D, NN)", RP1.cloud_keypoints, RP2.cloud_keypoints, c, has_gt, Tgt, tau, n_matchable, t, st);
        }
        {
            pcl::PointCloud<pcl::FPFHSignature33> dm, ds;
            pcl::FPFHEstimationOMP<PointXYZ, pcl::Normal, pcl::FPFHSignature33> fe; fe.setNumberOfThreads(1); fe.setRadiusSearch(R);
            double s0 = now_cpu();
            fe.setInputCloud(RP1.cloud_keypoints.makeShared()); fe.setSearchSurface(model.makeShared()); fe.setInputNormals(nm); fe.compute(dm);
            fe.setInputCloud(RP2.cloud_keypoints.makeShared()); fe.setSearchSurface(scene.makeShared()); fe.setInputNormals(ns); fe.compute(ds);
            double t = now_cpu() - s0;
            printf("Time taken for Feature Descriptor Extraction (FPFH): %.3f s CPU\n", t);
            pcl::Correspondences c = nn_match<pcl::FPFHSignature33, 33>(dm, ds, get_fpfh);
            evaluate("FPFH (33-D, NN)", RP1.cloud_keypoints, RP2.cloud_keypoints, c, has_gt, Tgt, tau, n_matchable, t, st);
        }

        printf("%-30s %9s %8s %8s %9s %8s %8s %9s %9s\n", "descriptor", "t_desc[s]", "matches", "correct", "precision", "recall", "ransac", "rot[deg]", "trans[m]");
        for (size_t i = 0; i < st.size(); i++) {
            const Stats &s = st[i];
            if (s.has_gt)
                printf("%-30s %9.3f %8zu %8zu %9.3f %8.3f %8zu %9.2f %9.4f\n", s.name.c_str(), s.t_desc, s.n_matches, s.n_correct,
                       s.n_matches ? (double)s.n_correct / s.n_matches : 0.0, s.n_matchable ? (double)s.n_correct / s.n_matchable : 0.0,
                       s.ransac_inliers, s.rot_err_deg, s.trans_err);
            else
                printf("%-30s %9.3f %8zu %8s %9s %8s %8zu %9s %9s\n", s.name.c_str(), s.t_desc, s.n_matches, "-", "-", "-", s.ransac_inliers, "-", "-");
        }
        if (has_gt && st[0].rot_err_deg >= 0 && st[0].rot_err_deg < 5 && st[0].trans_err < 0.02) n_hopd_pose_ok++;
        n_ok_pairs += st[0].n_matches > 0;
        all.push_back(st);
    }
    printf("\n[demo] pairs processed: %zu, pairs with 3DHoPD matches: %d, GT pairs: %d, GT pairs where 3DHoPD+RANSAC pose is correct (<5 deg, <2 cm): %d\n",
           all.size(), n_ok_pairs, n_gt_pairs, n_hopd_pose_ok);
    bool pass = all.size() == 6 && n_ok_pairs == 6 && n_gt_pairs > 0 && n_hopd_pose_ok == n_gt_pairs;
    printf("[demo] RESULT: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
