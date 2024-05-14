#include "utm_convert.h"

namespace pose_fusion {

bool LatLon2UTM(const Vec2d& latlon, UTMCoordinate& utm_coor) {
    long zone = 0;
    char char_north = 0;
    long ret = Convert_Geodetic_To_UTM(latlon[0] * math::kDEG2RAD, latlon[1] * math::kDEG2RAD, &zone, &char_north,
                                       &utm_coor.xy_[0], &utm_coor.xy_[1]);
    utm_coor.zone_ = (int)zone;
    utm_coor.north_ = char_north == 'N';

    return ret == 0;
}

bool UTM2LatLon(const UTMCoordinate& utm_coor, Vec2d& latlon) {
    bool ret = Convert_UTM_To_Geodetic((long)utm_coor.zone_, utm_coor.north_ ? 'N' : 'S', utm_coor.xy_[0],
                                       utm_coor.xy_[1], &latlon[0], &latlon[1]);
    latlon *= math::kRAD2DEG;
    return ret == 0;
}

bool ConvertGps2UTM(GNSS& gps_msg, const Vec2f& antenna_pos, const float& antenna_angle, const Vec3f& map_origin) {
    /// 经纬高转换为UTM
    UTMCoordinate utm_rtk;
    if (!LatLon2UTM(gps_msg.lat_lon_alt_.head<2>(), utm_rtk)) {
        return false;
    }
    utm_rtk.z_ = gps_msg.lat_lon_alt_[2];

    /// GPS heading 转成弧度
    float heading = 0;

    /// TWG 转到 TWB
    SE3f TBG(SO3f::rotZ(antenna_angle * math::kDEG2RAD), Vec3f(antenna_pos[0], antenna_pos[1], 0));
    SE3f TGB = TBG.inverse();

    /// 若指明地图原点，则减去地图原点
    float x = utm_rtk.xy_[0] - map_origin[0];
    float y = utm_rtk.xy_[1] - map_origin[1];
    float z = utm_rtk.z_ - map_origin[2];
    SE3f TWG(SO3f::rotZ(heading), Vec3f(x, y, z));
    SE3f TWB = TWG * TGB;

    gps_msg.utm_valid_ = true;
    gps_msg.utm_.xy_[0] = TWB.translation().x();
    gps_msg.utm_.xy_[1] = TWB.translation().y();
    gps_msg.utm_.z_ = TWB.translation().z();

    // 组装为仅有平移的SE3
    // 注意当安装偏移存在时，并不能实际推出车辆位姿
    gps_msg.utm_pose_ = SE3f(SO3f(), TWB.translation());

    return true;
}

bool ConvertGps2UTMOnlyTrans(GNSS& gps_msg) {
    /// 经纬高转换为UTM
    UTMCoordinate utm_rtk;
    LatLon2UTM(gps_msg.lat_lon_alt_.head<2>(), utm_rtk);
    gps_msg.utm_valid_ = true;
    gps_msg.utm_.xy_ = utm_rtk.xy_;
    gps_msg.utm_.z_ = gps_msg.lat_lon_alt_[2];
    gps_msg.utm_pose_ = SE3f(SO3f(), Vec3f(gps_msg.utm_.xy_[0], gps_msg.utm_.xy_[1], gps_msg.utm_.z_));
    return true;
}

}  // namespace pose_fusion