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

#include "test.h"

#include "CTiglError.h"
#include "ITiglWallUtils.h"
#include "tiglcommonfunctions.h"

#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRep_Builder.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <vector>

namespace
{

TopoDS_Face MakeRectangularFace(double xmin, double xmax, double ymin, double ymax, double z)
{
    const gp_Pln plane(gp_Pnt(0., 0., z), gp_Dir(0., 0., 1.));
    BRepBuilderAPI_MakeFace faceMaker(plane, xmin, xmax, ymin, ymax);
    EXPECT_TRUE(faceMaker.IsDone());
    return faceMaker.Face();
}

TopoDS_Shell MakeShell(const std::vector<TopoDS_Face>& faces)
{
    TopoDS_Shell shell;
    BRep_Builder builder;
    builder.MakeShell(shell);
    for (const TopoDS_Face& face : faces) {
        builder.Add(shell, face);
    }
    return shell;
}

} // namespace

TEST(TiglWallUtils, MultiFaceShellIntersectionsAreSortedAndUniqueWrapperIsStrict)
{
    const TopoDS_Shell shell = MakeShell({
        MakeRectangularFace(-1., 1., -1., 1., 1.),
        MakeRectangularFace(-1., 1., -1., 1., 0.)
    });

    const gp_Lin line(gp_Pnt(0., 0., -1.), gp_Dir(0., 0., 1.));
    const std::vector<gp_Pnt> intersections =
        tigl::GetLineShapeIntersections(shell, line, -10., 10.);

    ASSERT_EQ(intersections.size(), 2);
    EXPECT_NEAR(intersections[0].Z(), 0., 1.e-9);
    EXPECT_NEAR(intersections[1].Z(), 1., 1.e-9);
    EXPECT_THROW(tigl::GetUniqueLineShapeIntersection(shell, line, -10., 10.), tigl::CTiglError);
}

TEST(TiglWallUtils, SeamHitsAreGeometricallyDeduplicated)
{
    // Both faces share the seam x = 0, y in [-1, 1] in the z = 0 plane.
    const TopoDS_Shell shell = MakeShell({
        MakeRectangularFace(-1., 0., -1., 1., 0.),
        MakeRectangularFace(0., 1., -1., 1., 0.)
    });

    const gp_Lin seamLine(gp_Pnt(0., 0., -1.), gp_Dir(0., 0., 1.));
    const std::vector<gp_Pnt> intersections =
        tigl::GetLineShapeIntersections(shell, seamLine, -10., 10.);

    ASSERT_EQ(intersections.size(), 1);
    EXPECT_NEAR(intersections.front().X(), 0., 1.e-9);
    EXPECT_NEAR(intersections.front().Y(), 0., 1.e-9);
    EXPECT_NEAR(intersections.front().Z(), 0., 1.e-9);

    const gp_Pnt unique = tigl::GetUniqueLineShapeIntersection(shell, seamLine, -10., 10.);
    EXPECT_NEAR(unique.X(), 0., 1.e-9);
    EXPECT_NEAR(unique.Y(), 0., 1.e-9);
    EXPECT_NEAR(unique.Z(), 0., 1.e-9);
}

TEST(TiglWallUtils, ZeroHitsReturnEmptyAndThrowForUniqueWrapper)
{
    const TopoDS_Shell shell = MakeShell({MakeRectangularFace(-1., 1., -1., 1., 0.)});
    const gp_Lin missingLine(gp_Pnt(5., 5., -1.), gp_Dir(0., 0., 1.));

    const std::vector<gp_Pnt> intersections =
        tigl::GetLineShapeIntersections(shell, missingLine, -10., 10.);
    EXPECT_TRUE(intersections.empty());
    EXPECT_THROW(tigl::GetUniqueLineShapeIntersection(shell, missingLine, -10., 10.), tigl::CTiglError);
}

TEST(TiglWallUtils, AmbiguousHitsThrowForUniqueWrapper)
{
    const TopoDS_Shell shell = MakeShell({
        MakeRectangularFace(-1., 1., -1., 1., 0.),
        MakeRectangularFace(-1., 1., -1., 1., 1.)
    });
    const gp_Lin line(gp_Pnt(0., 0., -1.), gp_Dir(0., 0., 1.));

    EXPECT_EQ(tigl::GetLineShapeIntersections(shell, line, -10., 10.).size(), 2);
    EXPECT_THROW(tigl::GetUniqueLineShapeIntersection(shell, line, -10., 10.), tigl::CTiglError);
}


TEST(TiglWallUtils, RetainedFlushSelectionHandlesConnectedAndDisconnectedRegions)
{
    const TopoDS_Face panel = MakeRectangularFace(-1., 1., -1., 1., 0.);
    const TopoDS_Face left = MakeRectangularFace(-1., 0., -1., 1., 0.);

    TopoDS_Compound singleFace;
    BRep_Builder builder;
    builder.MakeCompound(singleFace);
    builder.Add(singleFace, left);

    // A point on the retained side selects the unique face.
    const std::vector<TopoDS_Face> retained =
        tigl::SelectRetainedFlushFaces(singleFace, panel, gp_Pnt(-0.5, 0., 0.));
    ASSERT_EQ(retained.size(), 1);

    // No face contains the adjacent reference point: must throw, not silently skip flushing.
    EXPECT_THROW(tigl::SelectRetainedFlushFaces(singleFace, panel, gp_Pnt(0.5, 0., 0.)),
                 tigl::CTiglError);

    // Genuinely disconnected retained faces both containing the reference point:
    // reject as ambiguous. The two faces are created independently and share no topology.
    const TopoDS_Face duplicateLeft = MakeRectangularFace(-1., 0., -1., 1., 0.);
    TopoDS_Compound disconnectedResult;
    builder.MakeCompound(disconnectedResult);
    builder.Add(disconnectedResult, left);
    builder.Add(disconnectedResult, duplicateLeft);
    EXPECT_THROW(tigl::SelectRetainedFlushFaces(disconnectedResult, panel, gp_Pnt(-0.5, 0., 0.)),
                 tigl::CTiglError);

    // A valid retained panel split by a connected tool into multiple faces sharing a
    // seam must be accepted as one connected retained region.
    const gp_Pln splitPlane(gp_Pnt(0., 0., 0.), gp_Dir(1., 0., 0.));
    const TopoDS_Face splitter = BRepBuilderAPI_MakeFace(splitPlane, -2., 2., -2., 2.).Face();
    const TopoDS_Shape splitResult = SplitShape(panel, splitter);
    int splitFaceCount = 0;
    for (TopExp_Explorer explorer(splitResult, TopAbs_FACE); explorer.More(); explorer.Next()) {
        ++splitFaceCount;
    }
    ASSERT_GT(splitFaceCount, 1);
    // The adjacent point belongs to only one of the connected faces; every face
    // of the connected retained region must still be returned.
    const std::vector<TopoDS_Face> connectedRetained =
        tigl::SelectRetainedFlushFaces(splitResult, panel, gp_Pnt(-0.5, 0., 0.));
    EXPECT_EQ(connectedRetained.size(), static_cast<size_t>(splitFaceCount));
    EXPECT_GT(connectedRetained.size(), 1u);
    for (const TopoDS_Face& face : connectedRetained) {
        EXPECT_TRUE(IsPointInsideFace(panel, GetCentralFacePoint(face)));
    }
}

TEST(TiglWallUtils, FlushBoundaryValidationRejectsMissingBoundary)
{
    EXPECT_THROW(tigl::RequireFlushBoundaryForCutPlane(0, "TestWall"), tigl::CTiglError);
    EXPECT_NO_THROW(tigl::RequireFlushBoundaryForCutPlane(1, "TestWall"));
    EXPECT_NO_THROW(tigl::RequireFlushBoundaryForCutPlane(2, "TestWall"));
}


TEST(TiglWallUtils, RetainedFlushSelectionUsesReferencedShapeSides)
{
    const TopoDS_Face panel = MakeRectangularFace(-2., 2., -2., 2., 0.);
    const gp_Pln splitPlane(gp_Pnt(0., 0., 0.), gp_Dir(1., 0., 0.));
    const TopoDS_Face splitter = BRepBuilderAPI_MakeFace(splitPlane, -2., 2., -2., 2.).Face();
    const TopoDS_Shape splitResult = SplitShape(panel, splitter);
    const gp_Pnt leftPoint(-0.5, 0., 0.);

    // Opposite sides of the planar referenced shape must not be merged.
    const std::vector<TopoDS_Face> oppositeSides =
        tigl::SelectRetainedFlushFaces(splitResult, panel, leftPoint, &splitter);
    ASSERT_EQ(oppositeSides.size(), 1u);

    // Valid connected multi-face retained region split by a multi-face shell:
    // both panel halves lie on the same side of the V-shaped referenced shell,
    // while their shared seam edge lies on the shell ridge. Both faces must be
    // returned even though the adjacent point belongs to only the left face.
    const double k = 0.5;
    const gp_Pln roofLeftPlane(gp_Pnt(0., 0., 0.), gp_Dir(-k, 0., 1.));
    const gp_Pln roofRightPlane(gp_Pnt(0., 0., 0.), gp_Dir(k, 0., 1.));

    BRepBuilderAPI_MakePolygon leftPolygon;
    leftPolygon.Add(gp_Pnt(0., -2., 0.));
    leftPolygon.Add(gp_Pnt(-2., -2., 2. * k));
    leftPolygon.Add(gp_Pnt(-2., 2., 2. * k));
    leftPolygon.Add(gp_Pnt(0., 2., 0.));
    leftPolygon.Close();
    const TopoDS_Face roofLeft =
        BRepBuilderAPI_MakeFace(roofLeftPlane, leftPolygon.Wire(), Standard_True).Face();

    BRepBuilderAPI_MakePolygon rightPolygon;
    rightPolygon.Add(gp_Pnt(0., -2., 0.));
    rightPolygon.Add(gp_Pnt(2., -2., 2. * k));
    rightPolygon.Add(gp_Pnt(2., 2., 2. * k));
    rightPolygon.Add(gp_Pnt(0., 2., 0.));
    rightPolygon.Close();
    const TopoDS_Face roofRight =
        BRepBuilderAPI_MakeFace(roofRightPlane, rightPolygon.Wire(), Standard_True).Face();

    TopoDS_Compound roofShell;
    BRep_Builder builder;
    builder.MakeCompound(roofShell);
    builder.Add(roofShell, roofLeft);
    builder.Add(roofShell, roofRight);

    const std::vector<TopoDS_Face> sameSide =
        tigl::SelectRetainedFlushFaces(splitResult, panel, leftPoint, &roofShell);
    ASSERT_EQ(sameSide.size(), 2u);
    for (const TopoDS_Face& face : sameSide) {
        EXPECT_TRUE(IsPointInsideFace(panel, GetCentralFacePoint(face)));
    }
}
