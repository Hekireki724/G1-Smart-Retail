// FCL triangle narrow phase for the course's offline arm pose audit.
#include <fcl/fcl.h>
#include <memory>
#include <vector>

namespace {
using Geometry = std::shared_ptr<fcl::CollisionGeometryd>;
std::vector<Geometry> geometries;

fcl::Transform3d transform(const double *rotation, const double *position) {
  fcl::Transform3d result = fcl::Transform3d::Identity();
  result.linear() = Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(rotation);
  result.translation() = Eigen::Map<const Eigen::Vector3d>(position);
  return result;
}
}

extern "C" int load_mesh(const float* points, int count, const int* faces, int face_count) {
  std::vector<fcl::Vector3d> vertices;
  std::vector<fcl::Triangle> triangles;
  for (int i=0; i<count; ++i)
    vertices.emplace_back(points[3*i],points[3*i+1],points[3*i+2]);
  for (int i=0; i<face_count; ++i)
    triangles.emplace_back(faces[3*i],faces[3*i+1],faces[3*i+2]);
  auto mesh = std::make_shared<fcl::BVHModel<fcl::OBBRSSd>>();
  mesh->beginModel(face_count,count);
  mesh->addSubModel(vertices,triangles);
  mesh->endModel();
  geometries.push_back(mesh);
  return static_cast<int>(geometries.size()-1);
}

extern "C" int load_cylinder(double radius, double length) {
  geometries.push_back(std::make_shared<fcl::Cylinderd>(radius,length));
  return static_cast<int>(geometries.size()-1);
}

extern "C" int intersects(int a, const double* ra, const double* pa,
                          int b, const double* rb, const double* pb) {
  fcl::CollisionResultd result;
  fcl::collide(geometries.at(a).get(), transform(ra,pa),
               geometries.at(b).get(), transform(rb,pb), fcl::CollisionRequestd(), result);
  return result.isCollision();
}

extern "C" int load_box(double x, double y, double z) {
  geometries.push_back(std::make_shared<fcl::Boxd>(x, y, z));
  return static_cast<int>(geometries.size()-1);
}

extern "C" double separation(int a, const double* ra, const double* pa,
                             int b, const double* rb, const double* pb) {
  fcl::DistanceResultd result;
  return fcl::distance(geometries.at(a).get(), transform(ra,pa),
                       geometries.at(b).get(), transform(rb,pb), fcl::DistanceRequestd(), result);
}
