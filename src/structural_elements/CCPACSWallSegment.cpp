/* 
* Copyright (C) 2019 German Aerospace Center (DLR/SC)
*
* Created: 2019-05-14 Martin Siggel <Martin.Siggel@dlr.de> with Marko Alder <Marko.Alder@dlr.de>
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

#include "CCPACSWallSegment.h"
#include "generated/CPACSWallSegments.h"
#include "generated/CPACSWalls.h"
#include "CCPACSFuselageStructure.h"
#include "CCPACSFuselage.h"
#include "CCPACSVessel.h"
#include "CCPACSVesselStructure.h"
#include "CCPACSFuselageSegment.h"
#include "ITiglWallUtils.h"
#include "CNamedShape.h"
#include "CCPACSWallPosition.h"
#include "CTiglUIDManager.h"
#include "tiglcommonfunctions.h"
#include "to_string.h"

#include <Bnd_Box.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepTools_History.hxx>
#include <BRep_Tool.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{

struct WallPanelData
{
    gp_Pnt lower;
    gp_Pnt upper;
    gp_Pnt lowerNew;
    gp_Pnt upperNew;
    gp_Vec xVector;
    TopoDS_Face face;
    std::vector<TopoDS_Face> retainedFaces;
};

struct FlushSideInfo
{
    const TopoDS_Shape* shape = nullptr;
    gp_Pnt adjacentBasePoint;
    boost::optional<gp_Pln> plane;
};

thread_local std::vector<const tigl::CCPACSWallSegment*> wallsBeingBuilt;

struct WallBuildScope
{
    explicit WallBuildScope(const tigl::CCPACSWallSegment& wall) { wallsBeingBuilt.push_back(&wall); }
    ~WallBuildScope() { wallsBeingBuilt.pop_back(); }
};

FlushSideInfo GetFlushSide(const tigl::CCPACSWallPosition& position, const gp_Pnt& adjacentPoint)
{
    FlushSideInfo info;
    if (const auto& shape = position.GetShape()) {
        info.shape = &*shape;
        info.adjacentBasePoint = adjacentPoint;
        if (shape->ShapeType() == TopAbs_FACE) {
            const GeomLib_IsPlanarSurface planar(BRep_Tool::Surface(TopoDS::Face(*shape)));
            if (planar.IsPlanar()) {
                info.plane = planar.Plan();
                info.plane->SetLocation(position.GetBasePoint());
            }
        }
    }
    return info;
}

void ProjectFlushCorners(const gp_Pln& plane, const gp_Vec& direction, gp_Pnt& lower, gp_Pnt& upper)
{
    const gp_Vec normal(plane.Axis().Direction());
    const double denominator = normal.Dot(direction);
    if (std::abs(denominator) <= Precision::Angular() * direction.Magnitude()) {
        throw tigl::CTiglError("Cannot project flush wall corners parallel to the reference plane.");
    }
    for (gp_Pnt* point : {&lower, &upper}) {
        point->Translate(direction * (normal.Dot(gp_Vec(*point, plane.Location())) / denominator));
    }
}

TopTools_IndexedDataMapOfShapeListOfShape GetPanelEdges(const std::vector<TopoDS_Face>& faces)
{
    TopoDS_Builder builder;
    TopoDS_Compound panel;
    builder.MakeCompound(panel);
    for (const TopoDS_Face& face : faces) {
        builder.Add(panel, face);
    }
    TopTools_IndexedDataMapOfShapeListOfShape edges;
    TopExp::MapShapesAndUniqueAncestors(panel, TopAbs_EDGE, TopAbs_FACE, edges);
    return edges;
}

bool HasFlushBoundary(const std::vector<TopoDS_Face>& faces, const TopoDS_Shape& shape)
{
    const auto edges = GetPanelEdges(faces);
    BRepExtrema_DistShapeShape distance;
    distance.LoadS2(shape);
    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges.FindKey(i));
        if (edges(i).Extent() != 1 || BRep_Tool::Degenerated(edge)) {
            continue;
        }
        const BRepAdaptor_Curve curve(edge);
        const double first = curve.FirstParameter();
        const double last = curve.LastParameter();
        if (!(last > first)) {
            continue;
        }
        const gp_Pnt edgeStart = curve.Value(first);
        bool onShape = true;
        bool hasLength = false;
        for (double fraction : {0., 1., .5, .25, .75, .125, .375, .625, .875}) {
            const gp_Pnt point = curve.Value(first + (last - first) * fraction);
            distance.LoadS1(BRepBuilderAPI_MakeVertex(point).Vertex());
            if (!distance.Perform() || distance.Value() > 1.e-4) {
                onShape = false;
                break;
            }
            hasLength = hasLength || edgeStart.SquareDistance(point) > 1.e-12;
        }
        if (onShape && hasLength) {
            return true;
        }
    }
    return false;
}

TopoDS_Shape BuildExactExtendedCutShape(const std::vector<TopoDS_Face>& flushedFaces,
                                         const std::vector<gp_Vec>& translations)
{
    if (flushedFaces.empty()) {
        throw tigl::CTiglError("Cannot rebuild flushed wall cut plane: flushed panel has no faces.");
    }

    TopTools_ListOfShape wall;
    TopTools_ListOfShape extensions;
    for (const TopoDS_Face& face : flushedFaces) {
        wall.Append(face);
    }

    // Extend the actual flushed faces along the panel direction by sweeping
    // each boundary edge. This preserves the exact flushed boundary geometry,
    // including curved boundaries and concavities, without polygonal hulls.
    const auto edges = GetPanelEdges(flushedFaces);
    for (int i = 1; i <= edges.Extent(); ++i) {
        const TopoDS_Edge& edge = TopoDS::Edge(edges.FindKey(i));
        if (edges(i).Extent() != 1 || BRep_Tool::Degenerated(edge)) {
            continue;
        }
        const BRepAdaptor_Curve curve(edge);
        for (const gp_Vec& translation : translations) {
            if (translation.SquareMagnitude() <= 1.e-24 ||
                (curve.GetType() == GeomAbs_Line && curve.Line().Direction().IsParallel(gp_Dir(translation), Precision::Angular()))) {
                continue;
            }
            BRepPrimAPI_MakePrism prism(edge, translation);
            if (!prism.IsDone() || prism.Shape().IsNull()) {
                throw tigl::CTiglError("Cannot rebuild flushed wall cut plane: failed to extend panel boundary.");
            }
            extensions.Append(prism.Shape());
        }
    }

    if (extensions.IsEmpty()) {
        TopoDS_Builder builder;
        TopoDS_Compound cut;
        builder.MakeCompound(cut);
        for (const TopoDS_Shape& face : wall) {
            builder.Add(cut, face);
        }
        return cut;
    }

    BRepAlgoAPI_Fuse fuse;
    fuse.SetArguments(wall);
    fuse.SetTools(extensions);
    fuse.SetNonDestructive(Standard_True);
    fuse.Build();
    if (!fuse.IsDone() || fuse.Shape().IsNull()) {
        throw tigl::CTiglError("Cannot rebuild flushed wall cut plane: boolean union failed.");
    }

    ShapeUpgrade_UnifySameDomain unifier(fuse.Shape(), Standard_True, Standard_True, Standard_False);
    unifier.Build();
    const TopoDS_Shape result = unifier.Shape();
    if (result.IsNull()) {
        throw tigl::CTiglError("Cannot rebuild flushed wall cut plane: shape unification produced a null shape.");
    }
    return result;
}

} // namespace

namespace tigl
{

CCPACSWallSegment::CCPACSWallSegment(CCPACSWallSegments* parent, tigl::CTiglUIDManager* uidMgr)
    : generated::CPACSWallSegment(parent, uidMgr)
{
}

TopoDS_Compound CCPACSWallSegment::GetCutPlanes() const
{
    GetLoft();
    return _cutPlanes;
}

PNamedShape CCPACSWallSegment::GetLoft() const
{
    if (std::find(wallsBeingBuilt.begin(), wallsBeingBuilt.end(), this) != wallsBeingBuilt.end()) {
        throw CTiglError("Cyclic dependency while building wall segment \"" + GetDefaultedUID() + "\".");
    }
    return CTiglAbstractGeometricComponent::GetLoft();
}

void CCPACSWallSegment::SetPhi(const double& value)
{
    CPACSWallSegment::SetPhi(value);
    Invalidate();
}

void CCPACSWallSegment::SetDoubleSidedExtrusion(const boost::optional<bool>& value)
{
    CPACSWallSegment::SetDoubleSidedExtrusion(value);
    Invalidate();
}

void CCPACSWallSegment::SetFlushConnectionStart(const boost::optional<bool>& value)
{
    CPACSWallSegment::SetFlushConnectionStart(value);
    Invalidate();
}

void CCPACSWallSegment::SetFlushConnectionEnd(const boost::optional<bool>& value)
{
    CPACSWallSegment::SetFlushConnectionEnd(value);
    Invalidate();
}

void CCPACSWallSegment::InvalidateImpl(const boost::optional<std::string>& source) const
{
    Reset();
    _cutPlanes.Nullify();
}

const CCPACSWalls& CCPACSWallSegment::GetWalls() const
{
    return tigl::GetWalls(this);
}

const CCPACSFuselage& CCPACSWallSegment::GetFuselage() const
{
    return tigl::GetFuselage(this);
}

const CCPACSVessel& CCPACSWallSegment::GetVessel() const
{
    return tigl::GetVessel(this);
}

PNamedShape CCPACSWallSegment::BuildLoft() const
{
    const WallBuildScope buildScope(*this);
    // Use the parent bounding box diagonal to extend the wall beyond the model.
    double bboxSize;
    TopoDS_Shape parentShape;
    CTiglTransformation transformationMatrix;

    const bool isFuselage = GetParent()->GetParent()->IsParent<CCPACSFuselageStructure>();
    const bool isVessel = GetParent()->GetParent()->IsParent<CCPACSVesselStructure>();

    if (isFuselage) {
        const CCPACSFuselage& fuselage = GetFuselage();
        parentShape                    = fuselage.GetLoft()->Shape();
        transformationMatrix           = fuselage.GetTransformationMatrix();
        bboxSize                       = std::sqrt(fuselage.GetBoundingBox().SquareExtent());
    }
    else if (isVessel) {
        const CCPACSVessel& vessel = GetVessel();
        parentShape            = vessel.GetLoft()->Shape();
        transformationMatrix   = vessel.GetTransformationMatrix();
        bboxSize               = std::sqrt(vessel.GetBoundingBox().SquareExtent());
    }
    else {
        throw CTiglError("Parent of CCPACSWallSegment is neither a fuselage nor a vessel.");
    }

    const auto& wallPositionUIDs = GetWallPositionUIDs().GetWallPositionUIDs();
    const size_t nWallPositions = wallPositionUIDs.size();

    // list with base points:
    std::vector<gp_Pnt> basePoints;
    basePoints.reserve(nWallPositions);
    const auto& walls = GetWalls();
    for (const auto& uid : wallPositionUIDs) {
        basePoints.push_back(walls.GetWallPosition(uid).GetBasePoint());
    }

    FlushSideInfo startFlush;
    FlushSideInfo endFlush;
    std::vector<WallPanelData> panels;
    if (nWallPositions >= 2) {
        panels.reserve(nWallPositions - 1);
        if (GetFlushConnectionStart().value_or(false)) {
            startFlush = GetFlushSide(walls.GetWallPosition(wallPositionUIDs.front()), basePoints[1]);
        }
        if (GetFlushConnectionEnd().value_or(false)) {
            endFlush = GetFlushSide(walls.GetWallPosition(wallPositionUIDs.back()), basePoints[nWallPositions - 2]);
        }
    }

    const double uNegative = GetDoubleSidedExtrusion().value_or(false) ? -bboxSize : 0.;
    const double phiRad = Radians(GetPhi());
    const gp_Vec extrusion = transformationMatrix.Transform(gp_Vec(0., -sin(phiRad), cos(phiRad)));

    // build for untrimmed wall
    TopoDS_Builder builderWall;
    TopoDS_Compound wall;
    builderWall.MakeCompound(wall);

    for (size_t i = 1; i < nWallPositions; ++i) {
        const gp_Pnt& start = basePoints[i - 1];
        const gp_Pnt& end = basePoints[i];
        WallPanelData panel{start.Translated(uNegative * extrusion), start.Translated(bboxSize * extrusion),
                            end.Translated(uNegative * extrusion), end.Translated(bboxSize * extrusion),
                            gp_Vec(start, end), {}, {}};
        // A planar flush can add material on one side of the original endpoint.
        // Project before clipping to the parent, as in the legacy construction.
        if (i == 1 && startFlush.plane) {
            ProjectFlushCorners(*startFlush.plane, panel.xVector, panel.lower, panel.upper);
        }
        if (i + 1 == nWallPositions && endFlush.plane) {
            ProjectFlushCorners(*endFlush.plane, panel.xVector, panel.lowerNew, panel.upperNew);
        }
        panel.face = BuildFace(panel.lower, panel.lowerNew, panel.upper, panel.upperNew);
        builderWall.Add(wall, panel.face);
        panels.push_back(std::move(panel));
    }

    // Split all panels together, and assign each retained fragment using OCCT history.
    Handle(BRepTools_History) history;
    TopTools_IndexedMapOfShape splitFaces;
    TopExp::MapShapes(SplitShape(wall, parentShape, history), TopAbs_FACE, splitFaces);
    BRepClass3d_SolidClassifier classifier(parentShape);
    std::vector<bool> inside(splitFaces.Extent());
    std::vector<bool> assigned(splitFaces.Extent());
    for (int i = 1; i <= splitFaces.Extent(); ++i) {
        classifier.Perform(GetCentralFacePoint(TopoDS::Face(splitFaces(i))), Precision::Confusion());
        inside[i - 1] = classifier.State() == TopAbs_IN;
    }
    for (WallPanelData& panel : panels) {
        auto keepInsideFace = [&](const TopoDS_Shape& face) {
            const int index = splitFaces.FindIndex(face);
            if (index > 0 && inside[index - 1]) {
                panel.retainedFaces.push_back(TopoDS::Face(splitFaces(index)));
                assigned[index - 1] = true;
            }
        };
        keepInsideFace(panel.face);
        for (const TopoDS_Shape& face : history->Modified(panel.face)) {
            if (!face.IsSame(panel.face)) {
                keepInsideFace(face);
            }
        }
    }
    if (inside != assigned) {
        throw CTiglError("Cannot identify the source panel for a retained fragment of wall segment \"" + GetDefaultedUID() + "\".");
    }

    auto trimPanel = [&](WallPanelData& panel, const FlushSideInfo& flush) {
        if (panel.retainedFaces.empty()) {
            throw CTiglError("Flushing wall segment \"" + GetDefaultedUID() +
                             "\" could not find the panel after trimming it to the fuselage/vessel.");
        }
        TopoDS_Compound panelToTrim;
        builderWall.MakeCompound(panelToTrim);
        for (const auto& face : panel.retainedFaces) {
            builderWall.Add(panelToTrim, face);
        }
        // For planar flushes the projected panel is already on the intended side,
        // but clipping to the parent can still leave disconnected fragments.
        const TopoDS_Shape fragments = flush.plane ? TopoDS_Shape(panelToTrim) : SplitShape(panelToTrim, *flush.shape);
        panel.retainedFaces = SelectRetainedFlushFaces(fragments, flush.adjacentBasePoint,
                                                      flush.plane ? nullptr : flush.shape);
    };
    if (startFlush.shape) {
        trimPanel(panels.front(), startFlush);
    }
    if (endFlush.shape) {
        trimPanel(panels.back(), endFlush);
    }
    // On a two-position wall both operations affect the same panel. Check both
    // boundaries here, against the faces that will actually be used as cutters.
    auto validateBoundary = [&](const WallPanelData& panel, const FlushSideInfo& flush) {
        if (!HasFlushBoundary(panel.retainedFaces, *flush.shape)) {
            throw CTiglError("Cannot rebuild cut plane for flushed wall segment \"" + GetDefaultedUID() +
                             "\": no flush boundary was found against the referenced wall position shape.");
        }
    };
    if (startFlush.shape) {
        validateBoundary(panels.front(), startFlush);
    }
    if (endFlush.shape) {
        validateBoundary(panels.back(), endFlush);
    }

    builderWall.MakeCompound(wall);
    TopTools_IndexedMapOfShape retainedFaces;
    for (const WallPanelData& panel : panels) {
        for (const auto& face : panel.retainedFaces) {
            if (!retainedFaces.Contains(face)) {
                retainedFaces.Add(face);
                builderWall.Add(wall, face);
            }
        }
    }

    // Rebuild the cut planes only after flushing, so that subsequent
    // bounding-element cuts use the flushed wall geometry. The first and last
    // cutting faces keep their original outward enlargement along the panel.
    TopoDS_Compound cutPlanes;
    {
        TopoDS_Builder builderCutter;
        builderCutter.MakeCompound(cutPlanes);

        const size_t nPanels = panels.size();
        for (size_t panelIndex = 0; panelIndex < nPanels; ++panelIndex) {
            const WallPanelData& panel = panels[panelIndex];
            const bool isFirstPanel = panelIndex == 0;
            const bool isLastPanel  = panelIndex + 1 == nPanels;
            const bool flushStartHere = startFlush.shape && isFirstPanel;
            const bool flushEndHere   = endFlush.shape && isLastPanel;

            TopoDS_Shape cutShape;
            if (!(flushStartHere && !startFlush.plane) && !(flushEndHere && !endFlush.plane)) {
                gp_Pnt lowerCut    = panel.lower;
                gp_Pnt upperCut    = panel.upper;
                gp_Pnt lowerNewCut = panel.lowerNew;
                gp_Pnt upperNewCut = panel.upperNew;
                if (isFirstPanel) {
                    lowerCut.Translate(-bboxSize * panel.xVector);
                    upperCut.Translate(-bboxSize * panel.xVector);
                }
                if (isLastPanel) {
                    lowerNewCut.Translate(bboxSize * panel.xVector);
                    upperNewCut.Translate(bboxSize * panel.xVector);
                }
                cutShape = BuildFace(lowerCut, lowerNewCut, upperCut, upperNewCut);
            }
            else {
                std::vector<gp_Vec> translations;
                if (isFirstPanel) {
                    translations.push_back(panel.xVector * -bboxSize);
                }
                if (isLastPanel) {
                    translations.push_back(panel.xVector * bboxSize);
                }
                cutShape = BuildExactExtendedCutShape(panel.retainedFaces, translations);
            }
            for (TopExp_Explorer faceExplorer(cutShape, TopAbs_FACE); faceExplorer.More(); faceExplorer.Next()) {
                builderCutter.Add(cutPlanes, faceExplorer.Current());
            }
        }
    }

    // Cut the wall with bounding elements.
    if (GetBoundingElementUIDs()) {
        for (const auto& boundingElementUid : GetBoundingElementUIDs()->GetBoundingElementUIDs()) {
            const CCPACSWallSegment& boundingElement = GetWalls().GetWallSegment(boundingElementUid);
            TopoDS_Compound boundingCutPlane         = boundingElement.GetCutPlanes();
            TopoDS_Shape result                      = SplitShape(wall, boundingCutPlane);

            TopoDS_Compound cutWall;
            builderWall.MakeCompound(cutWall);
            TopTools_IndexedMapOfShape faceMap;
            TopExp::MapShapes(result, TopAbs_FACE, faceMap);

            // Loop over the split faces and check whether one of the
            // base points belongs to the face.
            for (int i = 0; i < faceMap.Extent(); ++i) {
                TopoDS_Face face = TopoDS::Face(faceMap(i + 1));
                for (auto point : basePoints) {
                    if (IsPointInsideFace(face, point)) {
                        builderWall.Add(cutWall, face);
                        break;
                    }
                }
            }
            wall = cutWall;
        } // loop over bounding elements
    } // if has bounding elements

    PNamedShape result(new CNamedShape(wall, GetDefaultedUID()));
    _cutPlanes = cutPlanes;
    return result;
}

} // namespace tigl
