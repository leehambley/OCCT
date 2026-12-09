// Star polygon (alternating radii 10/6) whose outline is ONE degree-1 B-spline edge with a knot at
// every corner. Compares BRepGProp default area, and cone volume (apex 3 below the face), with the
// exact shoelace values. Prints CSV: n, exact_area, area, exact_cone_volume, cone_volume, area_us
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepGProp.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepGProp_Domain.hxx>
#include <BRepGProp_Vinert.hxx>
#include <GProp_GProps.hxx>
#include <Geom_BSplineCurve.hxx>
#include <gp_Pln.hxx>
#include <NCollection_Array1.hxx>
#include <chrono>
#include <cmath>
#include <cstdio>
int main()
{
  std::printf("n,exact_area,area,exact_cone,cone,area_us\n");
  for (int N = 4; N <= 64; N += 2)
  {
    NCollection_Array1<gp_Pnt> P(1, N + 1); NCollection_Array1<double> K(1, N + 1); NCollection_Array1<int> M(1, N + 1);
    for (int i = 0; i < N; i++) { double a = 2 * M_PI * i / N, r = i % 2 == 0 ? 10. : 6.; P(i + 1) = gp_Pnt(r * cos(a), r * sin(a), 0); K(i + 1) = i; M(i + 1) = 1; }
    P(N + 1) = P(1); K(N + 1) = N; M(1) = M(N + 1) = 2;
    double A = 0; for (int i = 1; i <= N; i++) A += 0.5 * (P(i).X() * P(i + 1).Y() - P(i + 1).X() * P(i).Y());
    occ::handle<Geom_BSplineCurve> c = new Geom_BSplineCurve(P, K, M, 1);
    TopoDS_Face f = BRepBuilderAPI_MakeFace(gp_Pln(), BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire()).Face();
    GProp_GProps g; auto t0 = std::chrono::steady_clock::now();
    const int reps = 200; for (int r = 0; r < reps; r++) { GProp_GProps gg; BRepGProp::SurfaceProperties(f, gg); g = gg; }
    double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / reps;
    BRepGProp_Face bf(f); BRepGProp_Domain d(f); BRepGProp_Vinert v(bf, d, gp_Pnt(0, 0, -3));
    std::printf("%d,%.12f,%.12f,%.12f,%.12f,%.2f\n", N, A, g.Mass(), A, v.Mass(), us);
  }
}
