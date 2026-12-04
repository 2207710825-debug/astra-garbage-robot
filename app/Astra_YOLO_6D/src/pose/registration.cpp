#include "registration.hpp"
#include <opencv2/flann.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pose {
using Rot = Eigen::Matrix3d;
using Transform = Eigen::Isometry3d;

Basis principalAxes(const Cloud& cloud) {
    Basis basis;
    basis.center = Vec::Zero();
    for (const auto& p : cloud) basis.center += p;
    basis.center /= double(cloud.size());
    Rot covariance = Rot::Zero();
    for (const auto& p : cloud) {
        const Vec d = p - basis.center;
        covariance += d*d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Rot> solver(covariance / double(cloud.size()));
    if (solver.info() != Eigen::Success) throw std::runtime_error("PCA failed");
    basis.eigenvalues = solver.eigenvalues().reverse();
    basis.axes.col(0) = solver.eigenvectors().col(2);
    basis.axes.col(1) = solver.eigenvectors().col(1);
    basis.axes.col(2) = basis.axes.col(0).cross(basis.axes.col(1));
    return basis;
}

Json matrixRows(const Eigen::MatrixXd& m) {
    Json rows = Json::array();
    for (int i=0; i<m.rows(); ++i) {
        Json row = Json::array();
        for (int j=0; j<m.cols(); ++j) row.push_back(m(i,j));
        rows.push_back(row);
    }
    return rows;
}

struct Fit {
    Transform observed_to_model;
    double overlap, rmse, cost;
};

// Only the visible surface must find neighbours on the complete object model.
static Fit refine(const Transform& seed, cv::flann::Index& tree, const Cloud& model,
                  const Cloud& observed, double gate) {
    Transform t = seed;
    cv::Mat query(int(observed.size()),3,CV_32F), ids, dist2;
    Fit result{t, 0, gate, gate*gate};
    for (int step=0; step<=35; ++step) {
        Cloud a,b;
        for (int i=0; i<query.rows; ++i) {
            const Vec p = t*observed[i];
            for (int j=0; j<3; ++j) query.at<float>(i,j)=float(p[j]);
        }
        tree.knnSearch(query, ids, dist2, 1, cv::flann::SearchParams(32));
        double sum=0;
        for (int i=0; i<query.rows; ++i) {
            double d2 = dist2.at<float>(i);
            if (d2>gate*gate) continue;
            a.push_back(observed[i]);
            b.push_back(model.at(ids.at<int>(i)));
            sum+=d2;
        }
        if (a.size()<6) return {t, 0, gate, gate*gate};
        const double overlap=double(a.size())/observed.size();
        result={t, overlap, std::sqrt(sum/a.size()), sum/observed.size()+(1-overlap)*gate*gate};
        if (step==35) break;
        Vec am=Vec::Zero(), bm=Vec::Zero();
        for (size_t i=0;i<a.size();++i) {am+=a[i];bm+=b[i];}
        am/=double(a.size()); bm/=double(b.size());
        Rot cross=Rot::Zero();
        for (size_t i=0;i<a.size();++i) cross+=(a[i]-am)*(b[i]-bm).transpose();
        Eigen::JacobiSVD<Rot> svd(cross,Eigen::ComputeFullU|Eigen::ComputeFullV);
        if (svd.singularValues()[1] < 1e-8) return {t,0,gate,gate*gate};
        Rot flip=Rot::Identity();
        flip(2,2)=(svd.matrixV()*svd.matrixU().transpose()).determinant()<0?-1:1;
        Transform next=Transform::Identity();
        next.linear()=svd.matrixV()*flip*svd.matrixU().transpose();
        next.translation()=bm-next.linear()*am;
        if ((next.translation()-t.translation()).norm()<0.001 && (next.linear()-t.linear()).norm()<1e-5)
            break;
        t=next;
    }
    return result;
}

Json registerTemplate(const Cloud& model, const Cloud& observed, double gate,
                      double min_overlap, double max_rmse) {
    const Basis m=principalAxes(model), o=principalAxes(observed);
    if (m.eigenvalues[1]<1e-6 || o.eigenvalues[1]<1e-6)
        return {{"status","degenerate_geometry"}};
    cv::Mat points(int(model.size()),3,CV_32F);
    for (int i=0; i<points.rows; ++i)
        for(int j=0;j<3;++j) points.at<float>(i,j)=float(model[i][j]);
    cv::flann::Index tree(points,cv::flann::KDTreeIndexParams(1));
    std::vector<Fit> fits;
    std::array<int,3> perm={0,1,2};
    do {
        for (int a : {-1,1}) for(int b : {-1,1}) {
            Rot axes;
            axes.col(0)=a*m.axes.col(perm[0]); axes.col(1)=b*m.axes.col(perm[1]);
            axes.col(2)=axes.col(0).cross(axes.col(1));
            Transform seed=Transform::Identity();
            seed.linear()=axes*o.axes.transpose();
            seed.translation()=m.center-seed.linear()*o.center;
            fits.push_back(refine(seed,tree,model,observed,gate));
        }
    } while(std::next_permutation(perm.begin(),perm.end()));
    std::sort(fits.begin(),fits.end(),[](const Fit& l,const Fit& r){return l.cost<r.cost;});
    const Fit& best=fits.front();
    Json report={{"observed_overlap",best.overlap},{"inlier_rmse_mm",best.rmse}};
    if(best.overlap<min_overlap || best.rmse>max_rmse) {
        report["status"]="icp_rejected";
        return report;
    }
    for(const auto& alternative : fits) {
        if(alternative.cost>best.cost+1.0) break;  // tied to within 1 mm² clipped MSE
        double angle=Eigen::AngleAxisd(alternative.observed_to_model.linear()*
                                      best.observed_to_model.linear().transpose()).angle();
        if(angle>0.17 && alternative.overlap>=min_overlap && alternative.rmse<=max_rmse) {
            report["status"]="ambiguous_orientation";
            return report;
        }
    }
    report["status"]="model_pose_candidate";
    report["T_camera_object"]=matrixRows(best.observed_to_model.inverse().matrix());
    return report;
}
} // namespace pose
