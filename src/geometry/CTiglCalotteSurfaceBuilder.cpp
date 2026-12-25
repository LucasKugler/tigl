/*
* Copyright (c) 2026 German Aerospace Center (DLR/SC)
*
* Licensed under the Apache License, Version 2.0 (the "License");
* you may not use this file except in compliance with the License.
* You may obtain a copy of the License at
*
*     http://www.apache.org/licenses/LICENSE-2.0
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*/

#include "CTiglCalotteSurfaceBuilder.h"

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomConvert.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <gp.hxx>
#include <ShapeAnalysis_Wire.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>
#include <vector>

#include "CTiglError.h"
#include "tiglcommonfunctions.h"
#include "to_string.h"

namespace
{

double WireScale(const TopoDS_Wire& wire)
{
    Bnd_Box box;
    BRepBndLib::Add(wire, box);
    return std::sqrt(box.SquareExtent());
}

bool IsClosed(const TopoDS_Wire& wire, double tolerance)
{
    BRepTools_WireExplorer explorer(wire);
    if (!explorer.More()) {
        return false;
    }

    const TopoDS_Edge first = explorer.Current();
    TopoDS_Edge last = first;
    for (; explorer.More(); explorer.Next()) {
        last = explorer.Current();
    }
    return ::GetFirstPoint(first).Distance(::GetLastPoint(last)) <= tolerance;
}

double DistanceToCurve(const gp_Pnt& point,
                       const Handle(Geom_Curve)& curve,
                       double first,
                       double last)
{
    const GeomAPI_ProjectPointOnCurve projector(point, curve, first, last);
    if (projector.NbPoints() == 0) {
        throw tigl::CTiglError("CTiglCalotteSurfaceBuilder: could not project a point onto a frame edge");
    }
    return projector.LowerDistance();
}

void CheckConversion(const Handle(Geom_Curve)& original,
                     const Handle(Geom_BSplineCurve)& converted,
                     double first,
                     double last,
                     double tolerance)
{
    // Conversion may change the parameterization even when it preserves the
    // exact geometry (notably for rational circles). Compare in both directions
    // instead of comparing values at identical curve parameters.
    for (int i = 0; i <= 8; ++i) {
        const double fraction = static_cast<double>(i) / 8.0;
        const double originalParameter = first + (last - first) * fraction;
        const double convertedParameter = converted->FirstParameter() +
                                          (converted->LastParameter() - converted->FirstParameter()) * fraction;

        const double originalToConverted = DistanceToCurve(original->Value(originalParameter),
                                                           converted,
                                                           converted->FirstParameter(),
                                                           converted->LastParameter());
        const double convertedToOriginal = DistanceToCurve(converted->Value(convertedParameter),
                                                           original,
                                                           first,
                                                           last);
        if (originalToConverted > tolerance || convertedToOriginal > tolerance) {
            throw tigl::CTiglError("CTiglCalotteSurfaceBuilder: frame edge conversion to a B-spline changes the boundary");
        }
    }
}

std::vector<Handle(Geom_BSplineCurve)> PrepareEdgeCurves(const TopoDS_Wire& wire, double tolerance)
{
    std::vector<Handle(Geom_BSplineCurve)> result;

    for (BRepTools_WireExplorer explorer(wire); explorer.More(); explorer.Next()) {
        const TopoDS_Edge edge = explorer.Current();

        TopLoc_Location location;
        double first = 0.0;
        double last = 0.0;
        const Handle(Geom_Curve)& basisCurve = BRep_Tool::Curve(edge, location, first, last);
        if (basisCurve.IsNull()) {
            throw tigl::CTiglError("CTiglCalotteSurfaceBuilder: frame edge has no 3D curve");
        }

        Handle(Geom_Curve) locatedCurve = Handle(Geom_Curve)::DownCast(basisCurve->Copy());
        locatedCurve->Transform(location.Transformation());
        Handle(Geom_TrimmedCurve) trimmedCurve = new Geom_TrimmedCurve(locatedCurve, first, last);
        Handle(Geom_BSplineCurve) curve = GeomConvert::CurveToBSplineCurve(trimmedCurve);
        if (curve.IsNull()) {
            throw tigl::CTiglError("CTiglCalotteSurfaceBuilder: could not convert frame edge to a B-spline");
        }

        if (curve->IsPeriodic()) {
            curve->SetNotPeriodic();
        }
        CheckConversion(trimmedCurve, curve, first, last, tolerance);

        const bool closed = trimmedCurve->StartPoint().Distance(trimmedCurve->EndPoint()) <= tolerance;
        const int segmentCount = closed ? 4 : 1;
        const double convertedFirst = curve->FirstParameter();
        const double convertedLast = curve->LastParameter();
        std::vector<Handle(Geom_BSplineCurve)> segments;
        for (int segment = 0; segment < segmentCount; ++segment) {
            const double u1 = convertedFirst + (convertedLast - convertedFirst) * static_cast<double>(segment) / segmentCount;
            const double u2 = convertedFirst + (convertedLast - convertedFirst) * static_cast<double>(segment + 1) / segmentCount;
            Handle(Geom_BSplineCurve) part = Handle(Geom_BSplineCurve)::DownCast(curve->Copy());
            part->Segment(u1, u2);
            segments.push_back(part);
        }

        if (edge.Orientation() == TopAbs_REVERSED) {
            std::reverse(segments.begin(), segments.end());
            for (auto& segment : segments) {
                segment->Reverse();
            }
        }

        result.insert(result.end(), segments.begin(), segments.end());
    }

    if (result.empty()) {
        throw tigl::CTiglError("CTiglCalotteSurfaceBuilder: frame wire has no edges");
    }
    return result;
}

void CheckPoles(const Handle(Geom_BSplineCurve)& curve, const gp_Pln& plane, double tolerance)
{
    const gp_Dir normal = plane.Axis().Direction();
    const gp_Pnt origin = plane.Location();

    for (int i = 1; i <= curve->NbPoles(); ++i) {
        const double weight = curve->Weight(i);
        if (!std::isfinite(weight) || weight <= gp::Resolution()) {
            throw tigl::CTiglError("CTiglCalotteSurfaceBuilder: frame edge has a non-positive or invalid weight");
        }

        const gp_Pnt pole = curve->Pole(i);
        const double distance = std::abs(gp_Vec(origin, pole).Dot(gp_Vec(normal)));
        if (!std::isfinite(distance) || distance > tolerance) {
            throw tigl::CTiglError("CTiglCalotteSurfaceBuilder: frame edge control poles are not planar");
        }
    }
}

Handle(Geom_BSplineSurface) BuildPatch(const Handle(Geom_BSplineCurve)& curve,
                                       const gp_Pnt& center,
                                       const gp_Dir& normal,
                                       double equivalentRadius,
                                       double depth)
{
    const double ratio = depth / equivalentRadius;
    const double middleScale = 0.5 * (1.0 + ratio * ratio);
    const double middleWeight = 1.0 / std::sqrt(1.0 + ratio * ratio);
    if (!std::isfinite(middleScale) || !std::isfinite(middleWeight) || middleWeight <= gp::Resolution()) {
        throw tigl::CTiglError("CTiglCalotteSurfaceBuilder: depth/equivalent-radius ratio is too large");
    }
    const gp_Vec axial(normal);
    const int poleCount = curve->NbPoles();

    TColgp_Array2OfPnt poles(1, poleCount, 1, 3);
    TColStd_Array2OfReal weights(1, poleCount, 1, 3);
    for (int i = 1; i <= poleCount; ++i) {
        const gp_Pnt pole = curve->Pole(i);
        const double weight = curve->Weight(i);

        poles.SetValue(i, 1, center.Translated(axial * depth));
        poles.SetValue(i, 2, center.Translated(gp_Vec(center, pole) * middleScale + axial * depth));
        poles.SetValue(i, 3, pole);

        weights.SetValue(i, 1, weight);
        weights.SetValue(i, 2, weight * middleWeight);
        weights.SetValue(i, 3, weight);
    }

    TColStd_Array1OfReal uKnots(1, curve->NbKnots());
    TColStd_Array1OfInteger uMults(1, curve->NbKnots());
    curve->Knots(uKnots);
    curve->Multiplicities(uMults);

    TColStd_Array1OfReal vKnots(1, 2);
    TColStd_Array1OfInteger vMults(1, 2);
    vKnots.SetValue(1, 0.0);
    vKnots.SetValue(2, 1.0);
    vMults.SetValue(1, 3);
    vMults.SetValue(2, 3);

    return new Geom_BSplineSurface(poles,
                                   weights,
                                   uKnots,
                                   vKnots,
                                   uMults,
                                   vMults,
                                   curve->Degree(),
                                   2,
                                   Standard_False,
                                   Standard_False);
}

} // namespace

namespace tigl
{

CTiglCalotteSurfaceBuilder::CTiglCalotteSurfaceBuilder(const TopoDS_Wire& wire,
                                                       const gp_Pln& plane,
                                                       double depth,
                                                       double tolerance)
    : m_wire(wire)
    , m_plane(plane)
    , m_depth(depth)
    , m_tolerance(tolerance)
{
}

TopoDS_Shape CTiglCalotteSurfaceBuilder::Build() const
{
    if (m_wire.IsNull()) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: frame wire is null");
    }
    if (!std::isfinite(m_depth) || m_depth <= 0.0) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: depth must be finite and positive");
    }
    if (!std::isfinite(m_tolerance) || m_tolerance <= 0.0) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: tolerance must be finite and positive");
    }

    const double scale = WireScale(m_wire);
    const double tolerance = std::max(m_tolerance, scale * 1.e-9);
    if (!std::isfinite(scale) || scale <= tolerance) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: frame wire is degenerate");
    }

    if (!IsClosed(m_wire, tolerance)) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: frame wire must be closed");
    }

    ShapeAnalysis_Wire wireAnalysis;
    wireAnalysis.Load(m_wire);
    if (wireAnalysis.CheckSelfIntersection()) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: frame wire is self-intersecting");
    }

    BRepBuilderAPI_MakeFace faceMaker(m_plane, m_wire, Standard_True);
    if (!faceMaker.IsDone()) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: frame wire must be planar and enclosed by a valid face");
    }
    const TopoDS_Face planarFace = faceMaker.Face();

    GProp_GProps properties;
    BRepGProp::SurfaceProperties(planarFace, properties);
    const double area = std::abs(properties.Mass());
    if (!std::isfinite(area) || area <= tolerance * tolerance) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: frame face has no positive area");
    }

    const double equivalentRadius = std::sqrt(area / M_PI);
    gp_Pnt center = properties.CentreOfMass();
    const gp_Dir normal = m_plane.Axis().Direction();
    const gp_Vec axial(normal);
    center = center.Translated(axial * (-gp_Vec(m_plane.Location(), center).Dot(axial)));

    const auto curves = PrepareEdgeCurves(m_wire, tolerance);

    BRepBuilderAPI_Sewing sewing(tolerance);
    sewing.SetNonManifoldMode(Standard_True);
    for (const auto& curve : curves) {
        CheckPoles(curve, m_plane, tolerance);
        const Handle(Geom_BSplineSurface) surface = BuildPatch(curve, center, normal, equivalentRadius, m_depth);
        BRepBuilderAPI_MakeFace patchMaker(surface, tolerance);
        if (!patchMaker.IsDone()) {
            throw CTiglError("CTiglCalotteSurfaceBuilder: could not create a calotte patch");
        }

        TopoDS_Face patch = patchMaker.Face();
        BRepLib::SameParameter(patch, tolerance, Standard_True);
        if (!BRepCheck_Analyzer(patch).IsValid()) {
            throw CTiglError("CTiglCalotteSurfaceBuilder: generated calotte patch is invalid");
        }
        sewing.Add(patch);
    }

    sewing.Perform();
    TopoDS_Shape result = sewing.SewedShape();
    if (result.IsNull()) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: sewing produced no shape");
    }
    if (sewing.NbMultipleEdges() != 0) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: calotte has non-manifold edges");
    }
    if (sewing.NbFreeEdges() != static_cast<int>(curves.size())) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: unexpected free-edge count " +
                         std_to_string(sewing.NbFreeEdges()) + ", expected " +
                         std_to_string(curves.size()));
    }

    TopExp_Explorer shellExplorer(result, TopAbs_SHELL);
    if (!shellExplorer.More()) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: sewing produced no shell");
    }
    result = shellExplorer.Current();
    shellExplorer.Next();
    if (shellExplorer.More()) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: sewing produced multiple disconnected shells");
    }

    int faceCount = 0;
    for (TopExp_Explorer faceExplorer(result, TopAbs_FACE); faceExplorer.More(); faceExplorer.Next()) {
        ++faceCount;
    }
    if (faceCount != static_cast<int>(curves.size())) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: unexpected face count " + std_to_string(faceCount) +
                         ", expected " + std_to_string(curves.size()));
    }

    BRepLib::SameParameter(result, tolerance, Standard_True);
    BRepLib::EncodeRegularity(result);
    if (!BRepCheck_Analyzer(result).IsValid()) {
        throw CTiglError("CTiglCalotteSurfaceBuilder: sewed calotte shell is invalid");
    }

    return result;
}

} // namespace tigl
