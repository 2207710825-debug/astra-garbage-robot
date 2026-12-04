#include "registration.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace fs=std::filesystem;
using pose::Cloud;
using pose::Json;
using pose::Vec;

static Json readJson(const fs::path& path) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open "+path.string());
    return Json::parse(in);
}

// Four-connected depth-continuous surface. Preserve the largest component inside this instance.
static std::vector<cv::Point> largestSurface(const cv::Mat& depth, cv::Mat valid, double jump) {
    std::vector<cv::Point> best;
    for(int y=0;y<valid.rows;y++) for(int x=0;x<valid.cols;x++) {
        if(!valid.at<uchar>(y,x)) continue;
        std::vector<cv::Point> component{{x,y}};
        valid.at<uchar>(y,x)=0;
        for(size_t k=0;k<component.size();k++) {
            auto p=component[k];
            for(auto offset : {cv::Point(1,0),cv::Point(-1,0),cv::Point(0,1),cv::Point(0,-1)}) {
                auto q=p+offset;
                if(q.x<0 || q.y<0 || q.x>=valid.cols || q.y>=valid.rows || !valid.at<uchar>(q)) continue;
                if(std::abs(int(depth.at<uint16_t>(p))-int(depth.at<uint16_t>(q)))>jump) continue;
                valid.at<uchar>(q)=0;
                component.push_back(q);
            }
        }
        if(component.size()>best.size()) best=std::move(component);
    }
    return best;
}

static Cloud voxelize(const Cloud& cloud,double mm) {
    struct Cell { Vec sum=Vec::Zero(); int count=0; };
    std::map<std::array<int,3>,Cell> bins;
    for(const auto& p:cloud) {
        auto& cell=bins[{int(std::floor(p.x()/mm)),int(std::floor(p.y()/mm)),int(std::floor(p.z()/mm))}];
        cell.sum+=p; ++cell.count;
    }
    Cloud out;
    for(const auto& entry:bins) out.push_back(entry.second.sum/entry.second.count);
    return out;
}

static Cloud readModel(const fs::path& file) {
    std::ifstream input(file);
    if(!input) throw std::runtime_error("Missing object-frame XYZ template: "+file.string());
    Cloud cloud;
    std::string line;
    while(std::getline(input,line)) {
        if(line.empty() || line[0]=='#') continue;
        Vec v; std::istringstream row(line);
        if(!(row>>v.x()>>v.y()>>v.z()) || !v.allFinite() || (row>>std::ws && !row.eof()))
            throw std::runtime_error("Expected three finite mm coordinates per XYZ line");
        cloud.push_back(v);
    }
    return cloud;
}

static void writeCloud(const fs::path& file,const Cloud& cloud) {
    std::ofstream out(file);
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out<<"ply\nformat ascii 1.0\ncomment units mm, color optical frame\nelement vertex "<<cloud.size()
       <<"\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
    out.precision(9);
    for(const Vec& p:cloud) out<<p.transpose()<<'\n';
    out.close();
}

int main(int argc,char** argv) {
    try {
        if(argc!=6 && argc!=7) throw std::runtime_error("Usage: vision6d_geometry SNAPSHOT MASK CONFIG_JSON CLASS OUT_DIR [RGB_CALIB_JSON]");
        fs::path src=argv[1], cfg=argv[3], out=argv[5];
        if (fs::exists(out/"result.json") || fs::exists(out/"cloud_mm.ply"))
            throw std::runtime_error("Choose a fresh geometry output directory");
        const auto c=readJson(cfg);
        const int lo=c.at("z_min_mm"), hi=c.at("z_max_mm"), erosion=c.at("mask_erode_px"), minpts=c.at("min_points");
        const double jump=c.at("neighbor_jump_mm"), voxel=c.at("voxel_mm"), gate=c.at("icp_gate_mm");
        const double overlap=c.at("min_observed_overlap"), max_rmse=c.at("max_rmse_mm");
        if(lo<=0 || hi<=lo || hi>65535 || erosion<0 || erosion>50 || minpts<6 || jump<=0 || voxel<=0 ||
           gate<=0 || overlap<=0 || overlap>1 || max_rmse<=0) throw std::runtime_error("Invalid geometry thresholds");
        cv::FileStorage meta((src/"metadata.yaml").string(),cv::FileStorage::READ);
        if(!meta.isOpened() || int(meta["registration_enabled"])!=1 || double(meta["depth_unit_mm"])!=1 ||
           std::string(meta["depth_output_frame"])!="color_optical_frame")
            throw std::runtime_error("Expected D2C-enabled millimetre snapshot on the color grid");
        cv::Mat depth=cv::imread((src/"depth_raw_mm.png").string(),cv::IMREAD_UNCHANGED);
        cv::Mat mask=cv::imread(argv[2],cv::IMREAD_UNCHANGED);
        if(depth.empty() || depth.type()!=CV_16UC1 || mask.empty() || mask.type()!=CV_8UC1 || mask.size()!=depth.size())
            throw std::runtime_error("Expected matching uint16 depth and uint8 mask");
        for(auto key:{"color_resolution","depth_resolution"}) {
            auto r=meta[key];
            if(r.size()!=2 || int(r[0])!=depth.cols || int(r[1])!=depth.rows)
                throw std::runtime_error("Metadata grid mismatch");
        }
        auto intr=meta["depth_output_intrinsics"];
        cv::Matx33d K{double(intr["fx"]),0,double(intr["cx"]),0,double(intr["fy"]),double(intr["cy"]),0,0,1};
        std::vector<double> D;
        intr["distortion_opencv_k1_k2_p1_p2_k3"] >> D;
        std::string source=std::string(meta["intrinsics_source"]);
        if(argc==7) {
            auto calib=readJson(argv[6]);
            if(calib.at("grid")!="raw_rgb" || calib.at("resolution")!=Json({depth.cols,depth.rows}))
                throw std::runtime_error("RGB calibration grid mismatch");
            auto packed=calib.at("K").get<std::array<std::array<double,3>,3>>();
            for(int i=0;i<3;i++) for(int j=0;j<3;j++) K(i,j)=packed[i][j];
            D=calib.at("distortion").get<std::vector<double>>();
            source="rgb_chessboard";
        }
        if(!cv::checkRange(cv::Mat(K)) || K(0,0)<=0 || K(1,1)<=0 || D.size()!=5 || !cv::checkRange(cv::Mat(D)))
            throw std::runtime_error("Invalid intrinsics or distortion");
        if(erosion) cv::erode(mask,mask,cv::getStructuringElement(cv::MORPH_ELLIPSE,{2*erosion+1,2*erosion+1}));
        cv::Mat valid;
        cv::inRange(depth,lo,hi,valid);
        valid &= mask>0;
        auto pixels=largestSurface(depth,valid.clone(),jump);
        Json result={{"frame","color_optical_frame"},{"unit","mm"},{"class",argv[4]},{"intrinsics_source",source},
                     {"range_mask_pixels",cv::countNonZero(valid)},{"component_pixels",pixels.size()}};
        fs::create_directories(out);
        if(pixels.size()<size_t(minpts)) result["status"]="insufficient_depth";
        else {
            std::vector<cv::Point2d> uv(pixels.begin(),pixels.end()), rays;
            cv::undistortPoints(uv,rays,K,D);
            Cloud cloud; cloud.reserve(pixels.size());
            for(size_t i=0;i<pixels.size();++i) {
                double z=depth.at<uint16_t>(pixels[i]);
                cloud.emplace_back(rays[i].x*z,rays[i].y*z,z);
            }
            cloud=voxelize(cloud,voxel);
            writeCloud(out/"cloud_mm.ply",cloud);
            result["voxel_points"]=cloud.size();
            if(cloud.size()<6) result["status"]="insufficient_geometry";
            else {
                auto basis=pose::principalAxes(cloud);
                result["visible_centroid_mm"]={basis.center.x(),basis.center.y(),basis.center.z()};
                result["pca_axes_columns"]=pose::matrixRows(basis.axes);
                result["pca_variances_mm2"]={basis.eigenvalues[0],basis.eigenvalues[1],basis.eigenvalues[2]};
                result["status"]="visible_surface_only";
                if(c.at("templates").contains(argv[4])) {
                    fs::path path=cfg.parent_path()/c["templates"][argv[4]].get<std::string>();
                    Cloud model=voxelize(readModel(path),voxel);
                    if(model.size()<6) throw std::runtime_error("Template too small after voxelization");
                    result.update(pose::registerTemplate(model,cloud,gate,overlap,max_rmse));
                    result["template"]=path.string();
                }
            }
        }
        std::ofstream f(out/"result.json");
        f.exceptions(std::ios::failbit|std::ios::badbit);
        f<<result.dump(2)<<'\n'; f.close();
        return 0;
    } catch(const std::exception& e) { std::cerr<<"geometry: "<<e.what()<<'\n';return 1; }
}
