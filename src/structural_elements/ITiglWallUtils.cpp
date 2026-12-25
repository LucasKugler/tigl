/*
* Copyright (C) 2026 German Aerospace Center (DLR/SC)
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

#include "ITiglWallUtils.h"

#include "to_string.h"
#include "tiglcommonfunctions.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Geom_Surface.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <BRep_Tool.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <limits>
#include <vector>

namespace
{

bool EdgeLiesOnShape(const TopoDS_Edge& edge, BRepExtrema_DistShapeShape& distance)
{
    if (BRep_Tool::Degenerated(edge)) {
        return false;
    }
    const BRepAdaptor_Curve curve(edge);
    const double first = curve.FirstParameter();
    const double last  = curve.LastParameter();
    for (double fraction : {0.25, 0.5, 0.75}) {
        const double parameter = first + (last - first) * fraction;
        distance.LoadS1(BRepBuilderAPI_MakeVertex(curve.Value(parameter)).Vertex());
        if (!distance.Perform()) {
            throw tigl::CTiglError("Cannot classify shared flush edge against the referenced shape.");
        }
        if (distance.Value() > 1.e-4) {
            return false;
        }
    }
    return true;
}

int SideAtNearestPoint(const TopoDS_Face& toolFace, const gp_Pnt& nearestPoint, const gp_Pnt& testPoint)
{
    const Handle(Geom_Surface) surface = BRep_Tool::Surface(toolFace);
    if (surface.IsNull()) {
        return 0;
    }
    ShapeAnalysis_Surface projector(surface);
    const gp_Pnt2d uv = projector.ValueOfUV(nearestPoint, 1.e-6);
    GeomLProp_SLProps properties(surface, uv.X(), uv.Y(), 1, 1.e-6);
    if (!properties.IsNormalDefined()) {
        return 0;
    }
    gp_Vec normal = properties.Normal();
    if (toolFace.Orientation() == TopAbs_REVERSED) {
        normal.Reverse();
    }
    const double side = normal.Dot(gp_Vec(nearestPoint, testPoint));
    if (side > 1.e-7) {
        return 1;
    }
    if (side < -1.e-7) {
        return -1;
    }
    return 0;
}

int GetFaceSideSign(const TopoDS_Face& face, const TopoDS_Shape& shape)
{
    const gp_Pnt testPoint = GetCentralFacePoint(face);
    const TopoDS_Vertex vertex = BRepBuilderAPI_MakeVertex(testPoint).Vertex();
    double minDistance = std::numeric_limits<double>::max();
    int sign = 0;
    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
        const TopoDS_Face toolFace = TopoDS::Face(explorer.Current());
        BRepExtrema_DistShapeShape distance(vertex, toolFace);
        if (!distance.IsDone() || distance.Value() > minDistance + Precision::Confusion()) {
            continue;
        }
        const bool closer = distance.Value() < minDistance - Precision::Confusion();
        minDistance = std::min(minDistance, distance.Value());
        for (int i = 1; i <= distance.NbSolution(); ++i) {
            const int candidate = SideAtNearestPoint(toolFace, distance.PointOnShape2(i), testPoint);
            if (closer && i == 1) {
                sign = candidate;
            }
            else if (candidate != sign) {
                sign = 0;
            }
        }
    }
    return sign;
}

} // namespace

namespace tigl
{

std::vector<gp_Pnt> GetLineShapeIntersections(const TopoDS_Shape& shape,
                                              const gp_Lin& line,
                                              double firstParameter,
                                              double lastParameter,
                                              double tolerance)
{
    if (shape.IsNull()) {
        throw CTiglError("Cannot intersect a line with a null shape.");
    }
    if (!(tolerance > 0.)) {
        throw CTiglError("Tolerance for line/shape intersection must be positive.");
    }

    IntCurvesFace_ShapeIntersector intersector;
    intersector.Load(shape, tolerance);
    intersector.Perform(line, firstParameter, lastParameter);
    if (!intersector.IsDone()) {
        throw CTiglError("Line/shape intersection failed.");
    }

    struct Hit
    {
        double parameter;
        gp_Pnt point;
    };
    std::vector<Hit> hits;
    hits.reserve(intersector.NbPnt());
    for (int i = 1; i <= intersector.NbPnt(); ++i) {
        hits.push_back({intersector.WParameter(i), intersector.Pnt(i)});
    }

    std::sort(hits.begin(), hits.end(), [](const Hit& lhs, const Hit& rhs) {
        if (lhs.parameter != rhs.parameter) {
            return lhs.parameter < rhs.parameter;
        }
        if (lhs.point.X() != rhs.point.X()) {
            return lhs.point.X() < rhs.point.X();
        }
        if (lhs.point.Y() != rhs.point.Y()) {
            return lhs.point.Y() < rhs.point.Y();
        }
        return lhs.point.Z() < rhs.point.Z();
    });

    // Hits on shared edges of adjacent faces (seams) are returned once per face.
    // Collapse geometrically identical hits independent of their position in the
    // sorted hit list, so another nearby hit cannot prevent seam deduplication.
    std::vector<gp_Pnt> result;
    result.reserve(hits.size());
    for (const Hit& hit : hits) {
        bool duplicate = false;
        for (const gp_Pnt& existing : result) {
            if (existing.Distance(hit.point) <= tolerance) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) {
            result.push_back(hit.point);
        }
    }
    return result;
}

gp_Pnt GetUniqueLineShapeIntersection(const TopoDS_Shape& shape,
                                      const gp_Lin& line,
                                      double firstParameter,
                                      double lastParameter,
                                      double tolerance)
{
    const std::vector<gp_Pnt> intersections =
        GetLineShapeIntersections(shape, line, firstParameter, lastParameter, tolerance);
    if (intersections.size() != 1) {
        throw CTiglError("Number of distinct line/shape intersection points is not 1, but " +
                         std_to_string(intersections.size()));
    }
    return intersections.front();
}

std::vector<TopoDS_Face> SelectRetainedFlushFaces(const TopoDS_Shape& splitResult,
                                                  const gp_Pnt& adjacentBasePoint,
                                                  const TopoDS_Shape* referencedShape)
{
    TopTools_IndexedMapOfShape panelFaces;
    TopExp::MapShapes(splitResult, TopAbs_FACE, panelFaces);
    if (panelFaces.IsEmpty()) {
        throw CTiglError("Flush trimming produced no face on the referenced wall panel.");
    }

    std::vector<int> component(panelFaces.Extent() + 1);
    for (int i = 1; i <= panelFaces.Extent(); ++i) {
        component[i] = i;
    }
    auto findComponent = [&](int index) {
        while (component[static_cast<size_t>(index)] != index) {
            component[static_cast<size_t>(index)] =
                component[static_cast<size_t>(component[static_cast<size_t>(index)])];
            index = component[static_cast<size_t>(index)];
        }
        return index;
    };
    auto uniteComponents = [&](int a, int b) {
        a = findComponent(a);
        b = findComponent(b);
        if (a != b) {
            component[static_cast<size_t>(b)] = a;
        }
    };

    TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
    TopExp::MapShapesAndUniqueAncestors(splitResult, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
    BRepExtrema_DistShapeShape distance;
    if (referencedShape) {
        distance.LoadS2(*referencedShape);
    }
    std::vector<int> faceSides(component.size(), 0);
    for (int e = 1; e <= edgeFaces.Extent(); ++e) {
        const auto& incident = edgeFaces(e);
        const TopoDS_Edge& edge = TopoDS::Edge(edgeFaces.FindKey(e));
        if (incident.Extent() < 2 || BRep_Tool::Degenerated(edge)) {
            continue;
        }
        const bool onTool = referencedShape && EdgeLiesOnShape(edge, distance);
        // At a tool contact, join the faces on each side separately. Ordinary
        // shared edges need no surface projections to establish connectivity.
        int firstOnSide[2] = {};
        for (const TopoDS_Shape& face : incident) {
            const int index = panelFaces.FindIndex(face);
            int side = 0;
            if (onTool) {
                if (faceSides[index] == 0) {
                    faceSides[index] = GetFaceSideSign(TopoDS::Face(face), *referencedShape);
                }
                if (faceSides[index] == 0) {
                    throw CTiglError("Cannot determine the retained side at a shared flush edge.");
                }
                side = faceSides[index] > 0 ? 1 : 0;
            }
            if (firstOnSide[side] == 0) {
                firstOnSide[side] = index;
            }
            else {
                uniteComponents(firstOnSide[side], index);
            }
        }
    }

    int selectedRoot = 0;
    int containingRegions = 0;
    std::vector<bool> regionContainsPoint(component.size());
    for (int i = 1; i <= panelFaces.Extent(); ++i) {
        const int root = findComponent(i);
        if (!regionContainsPoint[root] && IsPointInsideFace(TopoDS::Face(panelFaces(i)), adjacentBasePoint)) {
            regionContainsPoint[root] = true;
            selectedRoot = root;
            ++containingRegions;
        }
    }
    if (containingRegions == 0) {
        throw CTiglError("Flush trimming produced no retained region containing the adjacent wall-position base point.");
    }
    if (containingRegions > 1) {
        throw CTiglError("Flush trimming is ambiguous: the adjacent wall-position base point lies in " +
                         std_to_string(containingRegions) + " disconnected retained regions.");
    }

    std::vector<TopoDS_Face> retainedFaces;
    for (int i = 1; i <= panelFaces.Extent(); ++i) {
        if (findComponent(i) == selectedRoot) {
            retainedFaces.push_back(TopoDS::Face(panelFaces(i)));
        }
    }
    return retainedFaces;
}

} // namespace tigl
