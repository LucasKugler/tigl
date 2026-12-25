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
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Tool.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Ax3.hxx>

#include <algorithm>
#include <cmath>
#include <limits>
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
};

struct FlushSideInfo
{
    const TopoDS_Shape* shape = nullptr;
    gp_Pnt adjacentBasePoint;
    std::vector<TopoDS_Face> retainedFaces;
    // 0: no flush boundary edge found, 1: straight boundary line, 2: curved boundary
    int boundaryType = 0;
    gp_Pnt boundaryPoint;
    gp_Dir boundaryDirection;
};

bool FaceLiesOnPanel(const TopoDS_Face& face, const TopoDS_Face& panel)
{
    return IsPointInsideFace(panel, GetCentralFacePoint(face));
}

std::vector<TopoDS_Face> GetFaces(const TopoDS_Shape& shape)
{
    TopTools_IndexedMapOfShape faceMap;
    TopExp::MapShapes(shape, TopAbs_FACE, faceMap);

    std::vector<TopoDS_Face> faces;
    faces.reserve(faceMap.Extent());
    for (int i = 1; i <= faceMap.Extent(); ++i) {
        faces.push_back(TopoDS::Face(faceMap(i)));
    }
    return faces;
}

double DistanceToShape(const gp_Pnt& point, const TopoDS_Shape& shape)
{
    BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(point).Vertex(), shape);
    distance.Perform();
    if (!distance.IsDone()) {
        return std::numeric_limits<double>::max();
    }
    return distance.Value();
}

bool IntersectLines(const gp_Pnt& p, const gp_Vec& d, const gp_Pnt& q, const gp_Vec& e, gp_Pnt& result)
{
    const gp_Vec a = d;
    const gp_Vec b = e;
    const gp_Vec n = a.Crossed(b);
    const double n2 = n.SquareMagnitude();
    if (n2 <= 1.e-24) {
        return false;
    }
    const gp_Vec w(p, q);
    const double t = w.Crossed(b).Dot(n) / n2;
    result = p.Translated(a * t);
    return gp_Lin(q, gp_Dir(b)).Distance(result) <= 1.e-5;
}

// Determines whether the flush boundary of the retained face(s) against the
// referenced shape is a single straight line. This is the case for legacy
// planar shapes and allows preserving their exact cut-plane construction.
int GetFlushBoundaryType(const std::vector<TopoDS_Face>& retainedFaces,
                         const TopoDS_Shape& shape,
                         gp_Pnt& origin,
                         gp_Dir& direction)
{
    constexpr double shapeTolerance = 1.e-4;
    constexpr double lineTolerance  = 1.e-4;

    std::vector<gp_Pnt> boundaryPoints;
    for (const TopoDS_Face& face : retainedFaces) {
        for (TopExp_Explorer explorer(face, TopAbs_EDGE); explorer.More(); explorer.Next()) {
            const BRepAdaptor_Curve curve(TopoDS::Edge(explorer.Current()));
            const double first = curve.FirstParameter();
            const double last  = curve.LastParameter();
            if (first == last) {
                continue;
            }
            std::vector<gp_Pnt> edgePoints;
            bool onShape = true;
            constexpr int samples = 9;
            for (int i = 0; i < samples; ++i) {
                const double parameter = first + (last - first) * static_cast<double>(i) / (samples - 1);
                const gp_Pnt point = curve.Value(parameter);
                edgePoints.push_back(point);
                if (DistanceToShape(point, shape) > shapeTolerance) {
                    onShape = false;
                    break;
                }
            }
            if (onShape) {
                boundaryPoints.insert(boundaryPoints.end(), edgePoints.begin(), edgePoints.end());
            }
        }
    }

    if (boundaryPoints.size() < 2) {
        return 0;
    }

    origin = boundaryPoints.front();
    gp_Vec lineVector;
    for (const gp_Pnt& point : boundaryPoints) {
        if (origin.Distance(point) > 1.e-6) {
            lineVector = gp_Vec(origin, point);
            break;
        }
    }
    if (lineVector.Magnitude() <= 1.e-6) {
        return 0;
    }
    direction = gp_Dir(lineVector);
    const gp_Lin boundaryLine(origin, direction);
    for (const gp_Pnt& point : boundaryPoints) {
        if (boundaryLine.Distance(point) > lineTolerance) {
            return 2;
        }
    }
    return 1;
}

bool ProjectFlushBoundaryCorners(const WallPanelData& panel,
                                 const FlushSideInfo& flushInfo,
                                 gp_Pnt& lowerCorner,
                                 gp_Pnt& upperCorner)
{
    if (flushInfo.boundaryType != 1) {
        return false;
    }
    const gp_Vec boundaryDirection(flushInfo.boundaryDirection);
    if (!IntersectLines(flushInfo.boundaryPoint, boundaryDirection, panel.lower, panel.xVector, lowerCorner)) {
        return false;
    }
    if (!IntersectLines(flushInfo.boundaryPoint, boundaryDirection, panel.upper, panel.xVector, upperCorner)) {
        return false;
    }
    return true;
}

TopoDS_Shape BuildExactExtendedCutShape(const std::vector<TopoDS_Face>& flushedFaces,
                                         const std::vector<gp_Vec>& translations)
{
    if (flushedFaces.empty()) {
        throw tigl::CTiglError("Cannot rebuild flushed wall cut plane: flushed panel has no faces.");
    }

    std::vector<TopoDS_Shape> pieces;
    for (const TopoDS_Face& face : flushedFaces) {
        pieces.push_back(face);
    }

    // Extend the actual flushed faces along the panel direction by sweeping
    // each boundary edge. This preserves the exact flushed boundary geometry,
    // including curved boundaries and concavities, without polygonal hulls.
    for (const TopoDS_Face& face : flushedFaces) {
        for (TopExp_Explorer explorer(face, TopAbs_EDGE); explorer.More(); explorer.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(explorer.Current());
            if (BRep_Tool::Degenerated(edge)) {
                continue;
            }
            for (const gp_Vec& translation : translations) {
                if (translation.SquareMagnitude() <= 1.e-24) {
                    continue;
                }
                BRepPrimAPI_MakePrism prism(edge, translation);
                prism.Build();
                if (!prism.IsDone()) {
                    throw tigl::CTiglError("Cannot rebuild flushed wall cut plane: failed to extend panel boundary.");
                }
                const TopoDS_Shape swept = prism.Shape();
                if (swept.IsNull()) {
                    continue;
                }
                for (TopExp_Explorer faceExplorer(swept, TopAbs_FACE); faceExplorer.More(); faceExplorer.Next()) {
                    pieces.push_back(faceExplorer.Current());
                }
            }
        }
    }

    TopoDS_Shape united = pieces.front();
    for (size_t i = 1; i < pieces.size(); ++i) {
        BRepAlgoAPI_Fuse fuse(united, pieces[i]);
        fuse.Build();
        if (!fuse.IsDone()) {
            throw tigl::CTiglError("Cannot rebuild flushed wall cut plane: boolean union failed.");
        }
        united = fuse.Shape();
        if (united.IsNull()) {
            throw tigl::CTiglError("Cannot rebuild flushed wall cut plane: boolean union produced a null shape.");
        }
    }

    ShapeUpgrade_UnifySameDomain unifier(united, Standard_True, Standard_True, Standard_False);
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
    // Makes sure, that the cut planes are already computed
    if (_cutPlanes.IsNull()) {
        BuildLoft();
    }
    return _cutPlanes;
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
    loft.clear();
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
    // A bounding box is created to use its diagonal as reference for the
    // extrusion length (edge length). This ensures that these always go
    //  beyond the model, but do not reach into infinity.
    Bnd_Box boundingBox;
    TopoDS_Shape parentShape;
    CTiglTransformation transformationMatrix;

    bool isFuselage = GetParent()->GetParent()->IsParent<CCPACSFuselageStructure>();
    bool isVessel     = GetParent()->GetParent()->IsParent<CCPACSVesselStructure>();

    if (isFuselage) {
        const CCPACSFuselage& fuselage = GetFuselage();
        parentShape                    = fuselage.GetLoft()->Shape();
        transformationMatrix           = fuselage.GetTransformationMatrix();
    }
    else if (isVessel) {
        const CCPACSVessel& vessel = GetVessel();
        parentShape            = vessel.GetLoft()->Shape();
        transformationMatrix   = vessel.GetTransformationMatrix();
    }
    else {
        throw CTiglError("Parent of CCPACSWallSegment is neither a fuselage nor a vessel.");
    }

    BRepBndLib::Add(parentShape, boundingBox);
    double bboxSize = sqrt(boundingBox.SquareExtent());

    const auto& wallPositionUIDs = GetWallPositionUIDs().GetWallPositionUIDs();
    size_t nWallPositions        = wallPositionUIDs.size();

    // list with base points:
    std::vector<gp_Pnt> basePoints;
    basePoints.reserve(nWallPositions);
    std::vector<WallPanelData> panels;
    if (nWallPositions > 0) {
        panels.reserve(nWallPositions - 1);
    }

    // extrusion in negative direction is realized by setting uNeg to
    // -bboxSize:
    bool negativeExtrusion = GetDoubleSidedExtrusion().value_or(false);
    double uPositive       = bboxSize;
    double uNegative       = 0.;
    if (negativeExtrusion) {
        uNegative = -bboxSize;
    }

    gp_Pnt upper, lower; // upper and lower extrusion points for each base point
    gp_Vec xVector; // vector from one base point to the next

    // build for untrimmed wall
    TopoDS_Builder builderWall;
    TopoDS_Compound wall;
    builderWall.MakeCompound(wall);

    size_t count      = 0;
    const auto& walls = GetWalls();
    for (auto wallPositionUID : wallPositionUIDs) {
        const CCPACSWallPosition& p = walls.GetWallPosition(wallPositionUID);

        // get current base point and x_vec pointing from previous base point to current
        gp_Pnt base_point = p.GetBasePoint();
        if (count > 0) {
            xVector = gp_Vec(basePoints.back(), base_point);
        }

        // extrusion vector
        double phiRad = Radians(GetPhi());
        gp_Vec extVec(0., -sin(phiRad), cos(phiRad));
        extVec = transformationMatrix.Transform(extVec);

        gp_Pnt upperNew = base_point.Translated(uPositive * extVec);
        gp_Pnt lowerNew = base_point.Translated(uNegative * extVec);

        // create the wall segment from the four corner points lower, upper, lower_new, upper_new
        if (count > 0) {
            TopoDS_Face face = BuildFace(lower, lowerNew, upper, upperNew);
            builderWall.Add(wall, face);
            panels.push_back({lower, upper, lowerNew, upperNew, xVector, face});
        }

        // store base_pnts and remember current lower and upper point for next position
        basePoints.push_back(base_point);
        upper = upperNew;
        lower = lowerNew;
        ++count;
    }

    // trim the wall
    // Step 1/2: Trim the wall by the fuselage / vessel
    {
        TopoDS_Compound cutWall;
        builderWall.MakeCompound(cutWall);

        TopoDS_Shape result = SplitShape(wall, parentShape);
        TopTools_IndexedMapOfShape faceMap;
        TopExp::MapShapes(result, TopAbs_FACE, faceMap);
        for (int i = 0; i < faceMap.Extent(); ++i) {
            // check if face center is on the interior of the fuselage / vessel
            TopoDS_Face face  = TopoDS::Face(faceMap(i + 1));
            gp_Pnt faceCenter = GetCentralFacePoint(face);

            BRepClass3d_SolidClassifier clas3d(parentShape);
            clas3d.Perform(faceCenter, Precision::Confusion());

            if (clas3d.State() == TopAbs_IN) {
                builderWall.Add(cutWall, face);
            }
        }
        wall = cutWall;
    }

    // Flush the first and/or last wall panels against the shape referenced by
    // the corresponding wall position. The panels are trimmed by splitting
    // them with the complete referenced shape; the side to keep is identified
    // by the base point of the adjacent wall position.
    FlushSideInfo startFlush;
    FlushSideInfo endFlush;
    std::vector<TopoDS_Face> currentWallFaces;
    bool didFlush = false;
    if (nWallPositions >= 2 && panels.size() == nWallPositions - 1) {
        const auto& firstPosition = walls.GetWallPosition(wallPositionUIDs.front());
        const auto& lastPosition  = walls.GetWallPosition(wallPositionUIDs.back());

        if (GetFlushConnectionStart().value_or(false)) {
            const auto& shape = firstPosition.GetShape();
            if (shape) {
                startFlush.shape = &(*shape);
                startFlush.adjacentBasePoint = basePoints.at(1);
                didFlush = true;
            }
        }

        if (GetFlushConnectionEnd().value_or(false)) {
            const auto& shape = lastPosition.GetShape();
            if (shape) {
                endFlush.shape = &(*shape);
                endFlush.adjacentBasePoint = basePoints.at(nWallPositions - 2);
                didFlush = true;
            }
        }

        if (didFlush) {
            std::vector<TopoDS_Face> wallFaces = GetFaces(wall);

            auto trimPanel = [&](size_t panelIndex, FlushSideInfo& flushInfo) {
                const TopoDS_Face& referencePanel = panels.at(panelIndex).face;
                std::vector<TopoDS_Face> remainingFaces;
                remainingFaces.reserve(wallFaces.size());
                TopoDS_Compound panelToTrim;
                TopoDS_Builder panelBuilder;
                panelBuilder.MakeCompound(panelToTrim);
                bool foundPanel = false;
                for (const auto& wallFace : wallFaces) {
                    if (FaceLiesOnPanel(wallFace, referencePanel)) {
                        panelBuilder.Add(panelToTrim, wallFace);
                        foundPanel = true;
                    }
                    else {
                        remainingFaces.push_back(wallFace);
                    }
                }
                if (!foundPanel) {
                    throw CTiglError("Flushing wall segment \"" + GetDefaultedUID() +
                                     "\" could not find the panel after trimming it to the fuselage/vessel.");
                }

                const TopoDS_Shape result = SplitShape(panelToTrim, *flushInfo.shape);
                flushInfo.retainedFaces =
                    SelectRetainedFlushFaces(result, referencePanel, flushInfo.adjacentBasePoint,
                                             flushInfo.shape);
                flushInfo.boundaryType =
                    GetFlushBoundaryType(flushInfo.retainedFaces, *flushInfo.shape,
                                         flushInfo.boundaryPoint, flushInfo.boundaryDirection);

                remainingFaces.insert(remainingFaces.end(),
                                      flushInfo.retainedFaces.begin(), flushInfo.retainedFaces.end());
                wallFaces.swap(remainingFaces);
            };

            if (startFlush.shape) {
                trimPanel(0, startFlush);
            }
            if (endFlush.shape) {
                trimPanel(panels.size() - 1, endFlush);
            }

            TopoDS_Compound flushedWall;
            TopoDS_Builder flushedBuilder;
            flushedBuilder.MakeCompound(flushedWall);
            for (const auto& wallFace : wallFaces) {
                flushedBuilder.Add(flushedWall, wallFace);
            }
            wall = flushedWall;
            currentWallFaces = wallFaces;
        }
    }

    // Rebuild the cut planes only after flushing, so that subsequent
    // bounding-element cuts use the flushed wall geometry. The first and last
    // cutting faces keep their original outward enlargement along the panel.
    {
        TopoDS_Builder builderCutter;
        TopoDS_Compound cutPlanes;
        builderCutter.MakeCompound(cutPlanes);

        const size_t nPanels = panels.size();
        for (size_t panelIndex = 0; panelIndex < nPanels; ++panelIndex) {
            const WallPanelData& panel = panels[panelIndex];
            const bool isFirstPanel = panelIndex == 0;
            const bool isLastPanel  = panelIndex + 1 == nPanels;
            const bool flushStartHere = startFlush.shape && isFirstPanel;
            const bool flushEndHere   = endFlush.shape && isLastPanel;

            gp_Pnt firstLower = panel.lower;
            gp_Pnt firstUpper = panel.upper;
            gp_Pnt lastLower  = panel.lowerNew;
            gp_Pnt lastUpper  = panel.upperNew;
            bool useLegacyProjection = true;

            if (flushStartHere) {
                RequireFlushBoundaryForCutPlane(startFlush.boundaryType, GetDefaultedUID());
                if (startFlush.boundaryType == 1) {
                    gp_Pnt projectedLower, projectedUpper;
                    if (ProjectFlushBoundaryCorners(panel, startFlush, projectedLower, projectedUpper)) {
                        firstLower = projectedLower;
                        firstUpper = projectedUpper;
                    }
                    else {
                        useLegacyProjection = false;
                    }
                }
                else if (startFlush.boundaryType == 2) {
                    useLegacyProjection = false;
                }
            }
            if (flushEndHere) {
                RequireFlushBoundaryForCutPlane(endFlush.boundaryType, GetDefaultedUID());
                if (endFlush.boundaryType == 1) {
                    gp_Pnt projectedLower, projectedUpper;
                    if (ProjectFlushBoundaryCorners(panel, endFlush, projectedLower, projectedUpper)) {
                        lastLower = projectedLower;
                        lastUpper = projectedUpper;
                    }
                    else {
                        useLegacyProjection = false;
                    }
                }
                else if (endFlush.boundaryType == 2) {
                    useLegacyProjection = false;
                }
            }

            TopoDS_Shape cutShape;
            if (useLegacyProjection) {
                gp_Pnt lowerCut    = firstLower;
                gp_Pnt upperCut    = firstUpper;
                gp_Pnt lowerNewCut = lastLower;
                gp_Pnt upperNewCut = lastUpper;
                if (isFirstPanel) {
                    lowerCut = firstLower.Translated(-bboxSize * panel.xVector);
                    upperCut = firstUpper.Translated(-bboxSize * panel.xVector);
                }
                if (isLastPanel) {
                    lowerNewCut = lastLower.Translated(bboxSize * panel.xVector);
                    upperNewCut = lastUpper.Translated(bboxSize * panel.xVector);
                }
                cutShape = BuildFace(lowerCut, lowerNewCut, upperCut, upperNewCut);
            }
            else {
                std::vector<TopoDS_Face> flushedFaces;
                for (const TopoDS_Face& face : currentWallFaces) {
                    if (FaceLiesOnPanel(face, panel.face)) {
                        flushedFaces.push_back(face);
                    }
                }
                std::vector<gp_Vec> translations;
                if (isFirstPanel) {
                    translations.push_back(panel.xVector * -bboxSize);
                }
                if (isLastPanel) {
                    translations.push_back(panel.xVector * bboxSize);
                }
                cutShape = BuildExactExtendedCutShape(flushedFaces, translations);
            }
            for (TopExp_Explorer faceExplorer(cutShape, TopAbs_FACE); faceExplorer.More(); faceExplorer.Next()) {
                builderCutter.Add(cutPlanes, faceExplorer.Current());
            }
        }
        _cutPlanes = cutPlanes;
    }

    // Step 2/2: Cut the wall with bounding elements:
    if (GetBoundingElementUIDs()) {
        for (std::string boundingElementUid : GetBoundingElementUIDs()->GetBoundingElementUIDs()) {
            const CCPACSWallSegment& boundingElement = GetWalls().GetWallSegment(boundingElementUid);
            TopoDS_Compound boundingCutPlane         = boundingElement.GetCutPlanes();
            TopoDS_Shape result                      = SplitShape(wall, boundingCutPlane);

            TopoDS_Compound cutWall;
            builderWall.MakeCompound(cutWall);
            TopTools_IndexedMapOfShape faceMap;
            TopExp::MapShapes(result, TopAbs_FACE, faceMap);

            // Loop over the split faces and check weather one of the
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

    return PNamedShape(new CNamedShape(wall, GetDefaultedUID()));
}

} // namespace tigl
