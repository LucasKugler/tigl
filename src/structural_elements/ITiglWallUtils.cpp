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

double DistancePointToShape(const gp_Pnt& point, const TopoDS_Shape& shape)
{
    BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(point).Vertex(), shape);
    distance.Perform();
    if (!distance.IsDone()) {
        return std::numeric_limits<double>::max();
    }
    return distance.Value();
}

bool PointLiesOnShape(const gp_Pnt& point, const TopoDS_Shape& shape)
{
    return DistancePointToShape(point, shape) <= 1.e-4;
}

bool EdgeLiesOnShape(const TopoDS_Edge& edge, const TopoDS_Shape& shape)
{
    if (BRep_Tool::Degenerated(edge)) {
        return false;
    }
    const BRepAdaptor_Curve curve(edge);
    const double first = curve.FirstParameter();
    const double last  = curve.LastParameter();
    if (first == last) {
        return PointLiesOnShape(curve.Value(first), shape);
    }
    for (double fraction : {0.25, 0.5, 0.75}) {
        const double parameter = first + (last - first) * fraction;
        if (!PointLiesOnShape(curve.Value(parameter), shape)) {
            return false;
        }
    }
    return true;
}

int GetFaceSideSign(const TopoDS_Face& face, const TopoDS_Shape& shape)
{
    const gp_Pnt testPoint = GetCentralFacePoint(face);
    double minDistance = std::numeric_limits<double>::max();
    TopoDS_Face nearestShapeFace;
    gp_Pnt nearestPoint;
    bool found = false;
    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
        const TopoDS_Face shapeFace = TopoDS::Face(explorer.Current());
        BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(testPoint).Vertex(), shapeFace);
        distance.Perform();
        if (!distance.IsDone() || distance.NbSolution() <= 0) {
            continue;
        }
        if (distance.Value() < minDistance) {
            minDistance = distance.Value();
            nearestShapeFace = shapeFace;
            nearestPoint = distance.PointOnShape2(1);
            found = true;
        }
    }
    if (!found) {
        return 0;
    }

    const Handle(Geom_Surface) surface = BRep_Tool::Surface(nearestShapeFace);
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
    if (nearestShapeFace.Orientation() == TopAbs_REVERSED) {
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

bool FacesConnectedByTopology(const TopoDS_Face& faceA,
                              const TopoDS_Face& faceB,
                              const TopTools_IndexedMapOfShape& edgesA,
                              const TopTools_IndexedMapOfShape& edgesB,
                              const TopTools_IndexedMapOfShape& verticesA,
                              const TopTools_IndexedMapOfShape& verticesB,
                              const TopoDS_Shape* referencedShape,
                              int sideA,
                              int sideB)
{
    bool hasSharedEdge = false;
    bool sharedTopologyOnShape = false;
    for (int i = 1; i <= edgesA.Extent(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edgesA(i));
        if (!edgesB.Contains(edge)) {
            continue;
        }
        hasSharedEdge = true;
        if (!referencedShape || !EdgeLiesOnShape(edge, *referencedShape)) {
            return true;
        }
        sharedTopologyOnShape = true;
    }
    if (!hasSharedEdge) {
        for (int i = 1; i <= verticesA.Extent(); ++i) {
            const TopoDS_Vertex& vertexA = TopoDS::Vertex(verticesA(i));
            if (!verticesB.Contains(vertexA)) {
                continue;
            }
            if (!referencedShape || !PointLiesOnShape(BRep_Tool::Pnt(vertexA), *referencedShape)) {
                return true;
            }
            sharedTopologyOnShape = true;
        }
    }

    if (referencedShape && sharedTopologyOnShape && sideA != 0 && sideB != 0) {
        // A seam on the referenced shape connects faces only when both faces
        // lie on the same side of the complete shape. This keeps multi-face
        // retained regions connected while separating opposite-side regions.
        return sideA == sideB;
    }
    (void)faceA;
    (void)faceB;
    return false;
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
                                                  const TopoDS_Face& referencePanel,
                                                  const gp_Pnt& adjacentBasePoint,
                                                  const TopoDS_Shape* referencedShape)
{
    std::vector<TopoDS_Face> panelFaces;
    for (TopExp_Explorer explorer(splitResult, TopAbs_FACE); explorer.More(); explorer.Next()) {
        const TopoDS_Face face = TopoDS::Face(explorer.Current());
        if (IsPointInsideFace(referencePanel, GetCentralFacePoint(face))) {
            panelFaces.push_back(face);
        }
    }
    if (panelFaces.empty()) {
        throw CTiglError("Flush trimming produced no face on the referenced wall panel.");
    }

    std::vector<int> component(panelFaces.size());
    for (size_t i = 0; i < component.size(); ++i) {
        component[i] = static_cast<int>(i);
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

    std::vector<TopTools_IndexedMapOfShape> faceEdges(panelFaces.size());
    std::vector<TopTools_IndexedMapOfShape> faceVertices(panelFaces.size());
    std::vector<int> faceSides(panelFaces.size(), 0);
    for (size_t i = 0; i < panelFaces.size(); ++i) {
        TopExp::MapShapes(panelFaces[i], TopAbs_EDGE, faceEdges[i]);
        TopExp::MapShapes(panelFaces[i], TopAbs_VERTEX, faceVertices[i]);
        if (referencedShape) {
            faceSides[i] = GetFaceSideSign(panelFaces[i], *referencedShape);
        }
    }
    for (size_t i = 0; i < panelFaces.size(); ++i) {
        for (size_t j = i + 1; j < panelFaces.size(); ++j) {
            if (FacesConnectedByTopology(panelFaces[i], panelFaces[j],
                                         faceEdges[i], faceEdges[j],
                                         faceVertices[i], faceVertices[j],
                                         referencedShape, faceSides[i], faceSides[j])) {
                uniteComponents(static_cast<int>(i), static_cast<int>(j));
            }
        }
    }

    std::vector<int> regionRoots;
    std::vector<bool> regionContainsPoint;
    for (size_t i = 0; i < panelFaces.size(); ++i) {
        const int root = findComponent(static_cast<int>(i));
        size_t regionIndex = 0;
        for (; regionIndex < regionRoots.size(); ++regionIndex) {
            if (regionRoots[regionIndex] == root) {
                break;
            }
        }
        if (regionIndex == regionRoots.size()) {
            regionRoots.push_back(root);
            regionContainsPoint.push_back(false);
        }
        if (IsPointInsideFace(panelFaces[i], adjacentBasePoint)) {
            regionContainsPoint[regionIndex] = true;
        }
    }

    int selectedRoot = -1;
    int containingRegions = 0;
    for (size_t i = 0; i < regionRoots.size(); ++i) {
        if (regionContainsPoint[i]) {
            selectedRoot = regionRoots[i];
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
    for (size_t i = 0; i < panelFaces.size(); ++i) {
        if (findComponent(static_cast<int>(i)) == selectedRoot) {
            retainedFaces.push_back(panelFaces[i]);
        }
    }
    return retainedFaces;
}

void RequireFlushBoundaryForCutPlane(int boundaryType, const std::string& context)
{
    if (boundaryType == 0) {
        throw CTiglError("Cannot rebuild cut plane for flushed wall segment \"" + context +
                         "\": no flush boundary was found against the referenced wall position shape.");
    }
}

} // namespace tigl
