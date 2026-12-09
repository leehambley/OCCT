// Real-geometry case: faces of a lens whose boundary edges have pcurves with many knot spans.
// Prints per face: index, max knot spans of any boundary pcurve, BRepGProp default area, mesh area (reference).
// With argument "dump" also writes the triangulation of the first face to face_mesh.txt.
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepAdaptor_Curve2d.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
static double meshArea(const TopoDS_Face& f, bool dump)
{
  TopLoc_Location l; auto t = BRep_Tool::Triangulation(f, l); double a = 0;
  std::ofstream o; if (dump) o.open("face_mesh.txt");
  for (int i = 1; i <= t->NbTriangles(); i++)
  {
    int n1, n2, n3; t->Triangle(i).Get(n1, n2, n3);
    gp_Pnt p1 = t->Node(n1), p2 = t->Node(n2), p3 = t->Node(n3);
    a += 0.5 * (gp_Vec(p1, p2) ^ gp_Vec(p1, p3)).Magnitude();
    if (dump) o << p1.X() << ' ' << p1.Y() << ' ' << p1.Z() << ' ' << p2.X() << ' ' << p2.Y() << ' ' << p2.Z() << ' ' << p3.X() << ' ' << p3.Y() << ' ' << p3.Z() << '\n';
  }
  return a;
}
int main(int argc, char** argv)
{
  const char* dir = argv[1]; bool dump = argc > 2 && !std::strcmp(argv[2], "dump");
  TopoDS_Shape s; BRep_Builder bb; BRepTools::Read(s, (std::string(dir) + "/all_bad_faces.brep").c_str(), bb);
  std::printf("face,max_spans,area_default,area_mesh,area_us\n"); int k = 0;
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next(), k++)
  {
    TopoDS_Face f = TopoDS::Face(e.Current()); int mx = 0;
    for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next())
    { BRepAdaptor_Curve2d c(TopoDS::Edge(x.Current()), f); if (c.GetType() == GeomAbs_BSplineCurve) mx = std::max(mx, c.BSpline()->NbKnots() - 1); }
    BRepMesh_IncrementalMesh(f, 0.0002, Standard_False, 0.02);
    double ma = meshArea(f, dump && k == 5);
    if (dump && k == 5) { BRepTools::Clean(f); BRepTools::Write(f, "lens_face.brep"); }
    GProp_GProps g; auto t0 = std::chrono::steady_clock::now(); BRepGProp::SurfaceProperties(f, g);
    double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%d,%d,%.6f,%.6f,%.0f\n", k, mx, g.Mass(), ma, us);
  }
}
