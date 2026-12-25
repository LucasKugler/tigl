/*
* Copyright (c) 2020 RISC Software GmbH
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
#include "tigl.h"

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <GProp_GProps.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <cmath>
#include <limits>
#include <vector>

#include "CNamedShape.h"
#include "tiglcommonfunctions.h"
#include "PNamedShape.h"
#include "CCPACSConfigurationManager.h"
#include "CCPACSConfiguration.h"
#include "CCPACSFrame.h"
#include "CCPACSPressureBulkhead.h"
#include "CCPACSPressureBulkheadAssemblyPosition.h"
#include "CCPACSFuselage.h"
#include "CCPACSWallPosition.h"
#include "CCPACSWallSegment.h"


TEST(TestFuselageFrame, bug694)
{
    const char* filename = "TestData/bugs/694/test_frame.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    // get the geometry of the frame and check for the correct position via bounding box
    const char* frameUid = "frame1";
    const tigl::CCPACSFrame& frame = config.GetUIDManager().ResolveObject<tigl::CCPACSFrame>(frameUid);
    const TopoDS_Shape frameShape = frame.GetGeometry(true);
    Bnd_Box frameBBox;
    BRepBndLib::Add(frameShape, frameBBox);

    const char* fuselageUid = "Fuselage";
    const tigl::CCPACSFuselage& fuselage = config.GetUIDManager().ResolveObject<tigl::CCPACSFuselage>(fuselageUid);
    const TopoDS_Shape fuselageShape = fuselage.GetLoft()->Shape();
    Bnd_Box fuselageBBox;
    BRepBndLib::Add(fuselageShape, fuselageBBox);

    // precision relative to Z extent of fuselage
    const double precision = 1.E-2 * (fuselageBBox.CornerMax().Z() - fuselageBBox.CornerMin().Z());

    // check that lower point of frame is above middle Z-coordinate of fuselage
    ASSERT_TRUE(frameBBox.CornerMin().Z() > (fuselageBBox.CornerMin().Z() + fuselageBBox.CornerMax().Z()) / 2.0);
    // check that upper point of frame is at top of fuselage
    ASSERT_NEAR(frameBBox.CornerMax().Z(), fuselageBBox.CornerMax().Z(), precision);
}

TEST(TestFuselageFrame, bug710)
{
    // The cpacs file is missing frame positionings. without them, neither the frame, nor the pressure bulkhead can be built.
    // TiGL should throw an error and not segfault when trying to build the pressure bulkhead

    const char* filename = "TestData/bugs/710/test_fuselage_walls_ex1.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    // get the geometry of the frame and check for the correct position via bounding box
    const char* uid = "pressureBulkhead1";
    const tigl::CCPACSPressureBulkheadAssemblyPosition& bhp = config.GetUIDManager().ResolveObject<tigl::CCPACSPressureBulkheadAssemblyPosition>(uid);
    tigl::CCPACSFrame& frame = config.GetUIDManager().ResolveObject<tigl::CCPACSFrame>(bhp.GetFrameUID());
    EXPECT_EQ(frame.GetFramePositions().size(), 0);

    ASSERT_THROW(bhp.GetGeometry(), tigl::CTiglError);
}

TEST(TestFuselageFrame, FlatPressureBulkheadRemainsPlanar)
{
    const char* filename = "TestData/test_fuselage_walls_ex1.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);
    const tigl::CCPACSPressureBulkheadAssemblyPosition& bulkhead =
        config.GetUIDManager().ResolveObject<tigl::CCPACSPressureBulkheadAssemblyPosition>("pressureBulkhead1");

    const TopoDS_Shape shape = bulkhead.GetGeometry(FUSELAGE_COORDINATE_SYSTEM);
    ASSERT_TRUE(BRepCheck_Analyzer(shape).IsValid());

    Bnd_Box box;
    BRepBndLib::AddOptimal(shape, box);
    EXPECT_NEAR(box.CornerMin().X(), 5.8, 1.e-6);
    EXPECT_NEAR(box.CornerMax().X(), 5.8, 1.e-6);
}

TEST(TestFuselageFrame, CurvedPressureBulkhead)
{
    const char* filename = "TestData/pressureBulkheadCurved.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);
    const tigl::CCPACSPressureBulkheadAssemblyPosition& bulkhead =
        config.GetUIDManager().ResolveObject<tigl::CCPACSPressureBulkheadAssemblyPosition>("pressureBulkhead1");
    tigl::CCPACSPressureBulkhead& element =
        config.GetUIDManager().ResolveObject<tigl::CCPACSPressureBulkhead>("pressureBulkheadElement1");

    TopoDS_Shape shape = bulkhead.GetGeometry(FUSELAGE_COORDINATE_SYSTEM);
    ASSERT_TRUE(BRepCheck_Analyzer(shape).IsValid());

    Bnd_Box box;
    BRepBndLib::AddOptimal(shape, box);
    EXPECT_NEAR(box.CornerMin().X(), 5.8, 1.e-5);
    EXPECT_NEAR(box.CornerMax().X(), 6.05, 1.e-5);

    GProp_GProps properties;
    BRepGProp::SurfaceProperties(shape, properties);
    const double initialArea = properties.Mass();

    // The ambiguous schema radius is ignored and changing it invalidates the cache.
    element.SetBulkheadCalotteRadiusAtFrame_choice2(456.0);
    shape = bulkhead.GetGeometry(FUSELAGE_COORDINATE_SYSTEM);
    Bnd_Box radiusBox;
    BRepBndLib::AddOptimal(shape, radiusBox);
    EXPECT_NEAR(radiusBox.CornerMin().X(), box.CornerMin().X(), 1.e-6);
    EXPECT_NEAR(radiusBox.CornerMax().X(), box.CornerMax().X(), 1.e-6);
    GProp_GProps radiusProperties;
    BRepGProp::SurfaceProperties(shape, radiusProperties);
    EXPECT_NEAR(radiusProperties.Mass(), initialArea, 1.e-6);

    // Changing the depth must invalidate and rebuild the cached geometry.
    element.SetMaxFlectionDepth_choice2(0.4);
    shape = bulkhead.GetGeometry(FUSELAGE_COORDINATE_SYSTEM);
    Bnd_Box depthBox;
    BRepBndLib::AddOptimal(shape, depthBox);
    EXPECT_NEAR(depthBox.CornerMin().X(), 5.8, 1.e-5);
    EXPECT_NEAR(depthBox.CornerMax().X(), 6.2, 1.e-5);

    element.SetBulkheadCalotteRadiusAtFrame_choice2(boost::none);
    EXPECT_THROW(bulkhead.GetGeometry(FUSELAGE_COORDINATE_SYSTEM), tigl::CTiglError);

    element.SetBulkheadCalotteRadiusAtFrame_choice2(123.0);
    element.SetMaxFlectionDepth_choice2(boost::none);
    EXPECT_THROW(bulkhead.GetGeometry(FUSELAGE_COORDINATE_SYSTEM), tigl::CTiglError);
}

TEST(TestFuselageFrame, CurvedPressureBulkheadWallPosition)
{
    const char* filename = "TestData/pressureBulkheadCurved.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);
    tigl::CCPACSWallPosition& wall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallPosition>("Wall2Position2");

    const gp_Pnt point = wall.GetBasePoint();
    // CCPACSWallPosition uses a 1e-5 line/surface intersector tolerance.
    EXPECT_NEAR(point.X(), 6.05, 5.e-5);
    EXPECT_NEAR(point.Y(), 0.0, 1.e-6);
    EXPECT_NEAR(point.Z(), 0.0, 1.e-6);
}

TEST(TestFuselageFrame, MajorCapWallPositionRejectsAmbiguousIntersection)
{
    const char* filename = "TestData/pressureBulkheadCurved.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);
    tigl::CCPACSPressureBulkhead& element =
        config.GetUIDManager().ResolveObject<tigl::CCPACSPressureBulkhead>("pressureBulkheadElement1");

    tigl::CCPACSFrame& frame = config.GetUIDManager().ResolveObject<tigl::CCPACSFrame>("C01");
    TopTools_IndexedMapOfShape wireMap;
    TopExp::MapShapes(frame.GetGeometry(true, FUSELAGE_COORDINATE_SYSTEM), TopAbs_WIRE, wireMap);
    ASSERT_EQ(wireMap.Extent(), 1);
    const TopoDS_Face frameFace = BRepBuilderAPI_MakeFace(TopoDS::Wire(wireMap(1))).Face();
    GProp_GProps frameProperties;
    BRepGProp::SurfaceProperties(frameFace, frameProperties);
    const double equivalentRadius = std::sqrt(std::abs(frameProperties.Mass()) / M_PI);
    element.SetMaxFlectionDepth_choice2(2.0 * equivalentRadius);

    const tigl::CCPACSPressureBulkheadAssemblyPosition& bulkhead =
        config.GetUIDManager().ResolveObject<tigl::CCPACSPressureBulkheadAssemblyPosition>("pressureBulkhead1");
    const TopoDS_Shape shape = bulkhead.GetGeometry(GLOBAL_COORDINATE_SYSTEM);
    IntCurvesFace_ShapeIntersector intersector;
    intersector.Load(shape, 1.e-5);
    intersector.Perform(gp_Lin(gp_Pnt(0.0, 1.1 * equivalentRadius, 0.0), gp_Dir(1.0, 0.0, 0.0)), -1.e6, 1.e6);
    ASSERT_EQ(intersector.NbPnt(), 2);

    tigl::CCPACSWallPosition& wall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallPosition>("Wall1Position6");
    wall.SetY(1.1 * equivalentRadius);
    wall.SetZ(0.0);
    EXPECT_THROW(wall.GetBasePoint(), tigl::CTiglError);
}


namespace
{

int CountFaces(const TopoDS_Shape& shape)
{
    TopTools_IndexedMapOfShape faceMap;
    TopExp::MapShapes(shape, TopAbs_FACE, faceMap);
    return faceMap.Extent();
}

double ShapeArea(const TopoDS_Shape& shape)
{
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(shape, properties);
    return properties.Mass();
}

double DistanceToShape(const gp_Pnt& point, const TopoDS_Shape& shape)
{
    BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(point).Vertex(), shape);
    EXPECT_TRUE(distance.IsDone());
    return distance.Value();
}

struct CurvedDomeBoundary
{
    bool found = false;
    double minX = std::numeric_limits<double>::max();
    double maxX = std::numeric_limits<double>::lowest();
    double maxChordDeviation = 0.;
    double maxY = std::numeric_limits<double>::lowest();
    double minY = std::numeric_limits<double>::max();
};

CurvedDomeBoundary FindCurvedDomeBoundary(const TopoDS_Shape& wallShape,
                                          const TopoDS_Shape& bulkheadShape)
{
    CurvedDomeBoundary result;
    TopTools_IndexedMapOfShape edgeMap;
    TopExp::MapShapes(wallShape, TopAbs_EDGE, edgeMap);
    for (int i = 1; i <= edgeMap.Extent(); ++i) {
        const TopoDS_Edge edge = TopoDS::Edge(edgeMap(i));
        const BRepAdaptor_Curve curve(edge);
        const double first = curve.FirstParameter();
        const double last = curve.LastParameter();
        if (first == last) {
            continue;
        }

        constexpr int samples = 9;
        std::vector<gp_Pnt> points;
        bool allOnDome = true;
        for (int j = 0; j < samples; ++j) {
            const double parameter = first + (last - first) * static_cast<double>(j) / (samples - 1);
            const gp_Pnt point = curve.Value(parameter);
            points.push_back(point);
            if (DistanceToShape(point, bulkheadShape) > 1.e-4) {
                allOnDome = false;
                break;
            }
        }
        if (!allOnDome) {
            continue;
        }

        const gp_Pnt p0 = points.front();
        const gp_Pnt p1 = points.back();
        if (p0.Distance(p1) < 1.e-3) {
            continue;
        }
        const gp_Vec chord(p0, p1);
        for (const gp_Pnt& point : points) {
            const double deviation =
                gp_Vec(p0, point).Crossed(chord).Magnitude() / chord.Magnitude();
            result.maxChordDeviation = std::max(result.maxChordDeviation, deviation);
            result.minX = std::min(result.minX, point.X());
            result.maxX = std::max(result.maxX, point.X());
            result.minY = std::min(result.minY, point.Y());
            result.maxY = std::max(result.maxY, point.Y());
        }
        result.found = true;
    }
    return result;
}

} // namespace

TEST(TestFuselageFrame, CurvedPressureBulkheadWallsFlushAndNoFlush)
{
    const char* filename = "TestData/pressureBulkheadCurvedWalls.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    auto getShape = [&](const char* uid) {
        const tigl::CCPACSWallSegment& wall =
            config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>(uid);
        return wall.GetLoft()->Shape();
    };

    const TopoDS_Shape startFlush   = getShape("WallStartFlush");
    const TopoDS_Shape startNoFlush = getShape("WallStartNoFlush");
    const TopoDS_Shape endFlush     = getShape("WallEndFlush");
    const TopoDS_Shape endNoFlush   = getShape("WallEndNoFlush");
    const TopoDS_Shape bothFlush    = getShape("WallBothFlush");
    const TopoDS_Shape bothNoFlush  = getShape("WallBothNoFlush");

    EXPECT_EQ(CountFaces(startFlush), 1);
    EXPECT_EQ(CountFaces(endFlush), 1);
    EXPECT_EQ(CountFaces(bothFlush), 2);
    EXPECT_LT(ShapeArea(startFlush), ShapeArea(startNoFlush));
    EXPECT_LT(ShapeArea(endFlush), ShapeArea(endNoFlush));
    EXPECT_LT(ShapeArea(bothFlush), ShapeArea(bothNoFlush));

    EXPECT_TRUE(BRepCheck_Analyzer(startFlush).IsValid());
    EXPECT_TRUE(BRepCheck_Analyzer(endFlush).IsValid());
    EXPECT_TRUE(BRepCheck_Analyzer(bothFlush).IsValid());
}

TEST(TestFuselageFrame, CurvedPressureBulkheadFlushProducesCurvedOffApexDomeBoundary)
{
    const char* filename = "TestData/pressureBulkheadCurvedWalls.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    const tigl::CCPACSPressureBulkheadAssemblyPosition& bulkhead =
        config.GetUIDManager().ResolveObject<tigl::CCPACSPressureBulkheadAssemblyPosition>("pressureBulkhead1");
    const TopoDS_Shape bulkheadShape = bulkhead.GetGeometry(FUSELAGE_COORDINATE_SYSTEM);
    ASSERT_GT(CountFaces(bulkheadShape), 1);

    const tigl::CCPACSWallPosition& apexPosition =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallPosition>("Wall2Position2");
    const gp_Pnt apex = apexPosition.GetBasePoint();

    for (const char* uid : {"WallStartFlush", "WallEndFlush"}) {
        const tigl::CCPACSWallSegment& wall =
            config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>(uid);
        const CurvedDomeBoundary boundary = FindCurvedDomeBoundary(wall.GetLoft()->Shape(), bulkheadShape);
        ASSERT_TRUE(boundary.found) << uid;
        EXPECT_GT(boundary.maxX - boundary.minX, 0.1) << uid;
        EXPECT_GT(boundary.maxX, 5.9) << uid;
        EXPECT_LT(boundary.maxX, apex.X() - 1.e-3) << uid;
        EXPECT_NEAR(boundary.minY, 0.3, 1.e-4) << uid;
        EXPECT_NEAR(boundary.maxY, 0.3, 1.e-4) << uid;
        EXPECT_GT(boundary.maxChordDeviation, 1.e-3) << uid;
    }

    const tigl::CCPACSWallSegment& bothFlushWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallBothFlush");
    const CurvedDomeBoundary bothBoundary =
        FindCurvedDomeBoundary(bothFlushWall.GetLoft()->Shape(), bulkheadShape);
    ASSERT_TRUE(bothBoundary.found);
    EXPECT_GT(bothBoundary.maxX - bothBoundary.minX, 0.1);
    EXPECT_LT(bothBoundary.minY, 0.);
    EXPECT_GT(bothBoundary.maxY, 0.);
    EXPECT_GT(bothBoundary.maxChordDeviation, 1.e-3);

    for (const char* uid : {"WallStartNoFlush", "WallEndNoFlush", "WallBothNoFlush"}) {
        const tigl::CCPACSWallSegment& wall =
            config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>(uid);
        EXPECT_FALSE(FindCurvedDomeBoundary(wall.GetLoft()->Shape(), bulkheadShape).found) << uid;
    }
}

TEST(TestFuselageFrame, CurvedPressureBulkheadFlushSettersInvalidateAndCutPlanesRebuild)
{
    const char* filename = "TestData/pressureBulkheadCurvedWalls.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    tigl::CCPACSWallSegment& startWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallStartFlush");
    const tigl::CCPACSWallSegment& startControl =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallStartNoFlush");
    const double flushedStartArea = ShapeArea(startWall.GetLoft()->Shape());
    const double controlStartArea = ShapeArea(startControl.GetLoft()->Shape());
    startWall.SetFlushConnectionStart(false);
    const double unflushedStartArea = ShapeArea(startWall.GetLoft()->Shape());
    EXPECT_NEAR(unflushedStartArea, controlStartArea, 1.e-6);
    startWall.SetFlushConnectionStart(true);
    EXPECT_NEAR(ShapeArea(startWall.GetLoft()->Shape()), flushedStartArea, 1.e-6);

    tigl::CCPACSWallSegment& endWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallEndFlush");
    const tigl::CCPACSWallSegment& endControl =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallEndNoFlush");
    const double flushedEndArea = ShapeArea(endWall.GetLoft()->Shape());
    const double controlEndArea = ShapeArea(endControl.GetLoft()->Shape());
    endWall.SetFlushConnectionEnd(false);
    const double unflushedEndArea = ShapeArea(endWall.GetLoft()->Shape());
    EXPECT_NEAR(unflushedEndArea, controlEndArea, 1.e-6);
    endWall.SetFlushConnectionEnd(true);
    EXPECT_NEAR(ShapeArea(endWall.GetLoft()->Shape()), flushedEndArea, 1.e-6);

    // Changing phi must also invalidate and rebuild the cached cut planes.
    tigl::CCPACSWallSegment& phiWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallEndFlush");
    Bnd_Box cutBoxBefore;
    BRepBndLib::AddOptimal(phiWall.GetCutPlanes(), cutBoxBefore);
    EXPECT_NEAR(cutBoxBefore.CornerMax().Y() - cutBoxBefore.CornerMin().Y(), 0., 1.e-6);
    phiWall.SetPhi(45.);
    Bnd_Box cutBoxAfter;
    BRepBndLib::AddOptimal(phiWall.GetCutPlanes(), cutBoxAfter);
    EXPECT_GT(cutBoxAfter.CornerMax().Y() - cutBoxAfter.CornerMin().Y(), 1.);
    EXPECT_FALSE(phiWall.GetLoft()->Shape().IsNull());
}

TEST(TestFuselageFrame, CurvedPressureBulkheadBoundingElementWithFlushedWall)
{
    const char* filename = "TestData/pressureBulkheadCurvedWalls.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    const tigl::CCPACSWallSegment& boundingWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallBoundedByFlushed");
    const TopoDS_Shape shape = boundingWall.GetLoft()->Shape();
    EXPECT_EQ(CountFaces(shape), 1);
    EXPECT_TRUE(BRepCheck_Analyzer(shape).IsValid());

    const tigl::CCPACSWallSegment& flushedWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallEndFlush");
    const TopoDS_Shape cutPlanes = flushedWall.GetCutPlanes();
    EXPECT_GT(CountFaces(cutPlanes), 0);
    EXPECT_TRUE(BRepCheck_Analyzer(cutPlanes).IsValid());

    Bnd_Box boundingBox;
    BRepBndLib::AddOptimal(shape, boundingBox);
    EXPECT_NEAR(boundingBox.CornerMax().Y(), 0.3, 1.e-6);
    EXPECT_LT(boundingBox.CornerMin().Y(), 0.3);

    // Geometric accuracy: the cut planes must contain the actual flushed wall
    // boundary without sampled convex-hull approximation error.
    const TopoDS_Shape flushedShape = flushedWall.GetLoft()->Shape();
    TopTools_IndexedMapOfShape faceMap;
    TopExp::MapShapes(flushedShape, TopAbs_FACE, faceMap);
    ASSERT_GT(faceMap.Extent(), 0);
    for (int i = 1; i <= faceMap.Extent(); ++i) {
        const TopoDS_Face face = TopoDS::Face(faceMap(i));
        EXPECT_LE(DistanceToShape(GetCentralFacePoint(face), cutPlanes), 1.e-5);
        TopTools_IndexedMapOfShape edgeMap;
        TopExp::MapShapes(face, TopAbs_EDGE, edgeMap);
        for (int j = 1; j <= edgeMap.Extent(); ++j) {
            const BRepAdaptor_Curve curve(TopoDS::Edge(edgeMap(j)));
            for (int k = 0; k <= 8; ++k) {
                const double parameter = curve.FirstParameter() +
                                         (curve.LastParameter() - curve.FirstParameter()) * k / 8.;
                EXPECT_LE(DistanceToShape(curve.Value(parameter), cutPlanes), 1.e-5);
            }
        }
    }
}

TEST(TestFuselageFrame, FlatPressureBulkheadFlushPreservesBehavior)
{
    const char* filename = "TestData/test_fuselage_walls_ex1.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    tigl::CCPACSWallSegment& wall1 =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("Wall1");
    tigl::CCPACSWallSegment& wall2 =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("Wall2");

    const TopoDS_Shape wall1Before = wall1.GetLoft()->Shape();
    const TopoDS_Shape wall2Before = wall2.GetLoft()->Shape();
    const double wall1AreaBefore = ShapeArea(wall1Before);
    const double wall2AreaBefore = ShapeArea(wall2Before);
    EXPECT_EQ(CountFaces(wall1Before), 2);
    EXPECT_EQ(CountFaces(wall2Before), 1);

    wall1.SetFlushConnectionEnd(true);
    wall2.SetFlushConnectionEnd(true);

    const TopoDS_Shape wall1After = wall1.GetLoft()->Shape();
    const TopoDS_Shape wall2After = wall2.GetLoft()->Shape();
    EXPECT_EQ(CountFaces(wall1After), 2);
    EXPECT_EQ(CountFaces(wall2After), 1);
    EXPECT_NEAR(ShapeArea(wall1After), wall1AreaBefore, 1.e-6);
    EXPECT_NEAR(ShapeArea(wall2After), wall2AreaBefore, 1.e-6);
    EXPECT_TRUE(BRepCheck_Analyzer(wall1After).IsValid());
    EXPECT_TRUE(BRepCheck_Analyzer(wall2After).IsValid());

    Bnd_Box wall2Box;
    BRepBndLib::AddOptimal(wall2After, wall2Box);
    EXPECT_NEAR(wall2Box.CornerMax().X(), 5.8, 1.e-6);
}


TEST(TestFuselageFrame, FlatPlanarFlushCutPlanesMatchLegacyGeometry)
{
    const char* filename = "TestData/pressureBulkheadFlatWallsFlush.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    tigl::CCPACSWallSegment& flushWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("FlatFlushLegacy");
    const tigl::CCPACSWallSegment& controlWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("FlatFlushNoFlush");
    const tigl::CCPACSWallPosition& insidePos =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallPosition>("FlatFlushInsidePos");
    const tigl::CCPACSWallPosition& sectionPos =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallPosition>("FlatFlushSectionPos");
    const tigl::CCPACSFuselage& fuselage =
        config.GetUIDManager().ResolveObject<tigl::CCPACSFuselage>("fuselage");

    ASSERT_TRUE(sectionPos.GetShape());
    const TopoDS_Face referenceFace = TopoDS::Face(*sectionPos.GetShape());
    GeomLib_IsPlanarSurface planar(BRep_Tool::Surface(referenceFace));
    ASSERT_TRUE(planar.IsPlanar());

    Bnd_Box fuselageBox;
    BRepBndLib::Add(fuselage.GetLoft()->Shape(), fuselageBox);
    const double bboxSize = std::sqrt(fuselageBox.SquareExtent());

    const gp_Pnt inside = insidePos.GetBasePoint();
    const gp_Pnt reference = sectionPos.GetBasePoint();
    const gp_Vec xVector(inside, reference);

    const double phiRad = flushWall.GetPhi() * M_PI / 180.;
    gp_Vec extrusion(0., -std::sin(phiRad), std::cos(phiRad));
    extrusion = fuselage.GetTransformationMatrix().Transform(extrusion);

    const bool doubleSided = flushWall.GetDoubleSidedExtrusion().value_or(false);
    const double uPositive = bboxSize;
    const double uNegative = doubleSided ? -bboxSize : 0.;

    const gp_Pnt lowerInside    = inside.Translated(uNegative * extrusion);
    const gp_Pnt upperInside    = inside.Translated(uPositive * extrusion);
    const gp_Pnt lowerReference = reference.Translated(uNegative * extrusion);
    const gp_Pnt upperReference = reference.Translated(uPositive * extrusion);

    // Replicate the exact legacy planar flush projection onto the infinite plane
    // of the referenced planar face, along the wall-position direction xVector.
    gp_Pln referencePlane = planar.Plan();
    referencePlane.SetLocation(reference);
    const gp_Vec planeNormal(referencePlane.Axis().Direction());
    const double denominator = planeNormal.Dot(xVector);
    ASSERT_NE(denominator, 0.);
    auto legacyProject = [&](const gp_Pnt& point) {
        const double t = planeNormal.Dot(gp_Vec(point, reference)) / denominator;
        return point.Translated(xVector * t);
    };

    const gp_Pnt projectedLowerReference = legacyProject(lowerReference);
    const gp_Pnt projectedUpperReference = legacyProject(upperReference);

    const gp_Pnt legacyLowerCut    = lowerInside.Translated(-bboxSize * xVector);
    const gp_Pnt legacyUpperCut    = upperInside.Translated(-bboxSize * xVector);
    const gp_Pnt legacyLowerNewCut = projectedLowerReference.Translated(bboxSize * xVector);
    const gp_Pnt legacyUpperNewCut = projectedUpperReference.Translated(bboxSize * xVector);

    std::vector<gp_Pnt> legacyPoints = {
        legacyLowerCut, legacyUpperCut, legacyLowerNewCut, legacyUpperNewCut
    };
    double expectedMinX = std::numeric_limits<double>::max();
    double expectedMaxX = std::numeric_limits<double>::lowest();
    double expectedMinY = std::numeric_limits<double>::max();
    double expectedMaxY = std::numeric_limits<double>::lowest();
    double expectedMinZ = std::numeric_limits<double>::max();
    double expectedMaxZ = std::numeric_limits<double>::lowest();
    for (const gp_Pnt& point : legacyPoints) {
        expectedMinX = std::min(expectedMinX, point.X());
        expectedMaxX = std::max(expectedMaxX, point.X());
        expectedMinY = std::min(expectedMinY, point.Y());
        expectedMaxY = std::max(expectedMaxY, point.Y());
        expectedMinZ = std::min(expectedMinZ, point.Z());
        expectedMaxZ = std::max(expectedMaxZ, point.Z());
    }

    Bnd_Box actualCutBox;
    BRepBndLib::AddOptimal(flushWall.GetCutPlanes(), actualCutBox);
    EXPECT_NEAR(actualCutBox.CornerMin().X(), expectedMinX, 1.e-4);
    EXPECT_NEAR(actualCutBox.CornerMax().X(), expectedMaxX, 1.e-4);
    EXPECT_NEAR(actualCutBox.CornerMin().Y(), expectedMinY, 1.e-4);
    EXPECT_NEAR(actualCutBox.CornerMax().Y(), expectedMaxY, 1.e-4);
    EXPECT_NEAR(actualCutBox.CornerMin().Z(), expectedMinZ, 1.e-4);
    EXPECT_NEAR(actualCutBox.CornerMax().Z(), expectedMaxZ, 1.e-4);

    // The flush must actually alter the cut plane compared with the no-flush control.
    Bnd_Box controlCutBox;
    BRepBndLib::AddOptimal(controlWall.GetCutPlanes(), controlCutBox);
    EXPECT_GT(std::abs(actualCutBox.CornerMax().X() - controlCutBox.CornerMax().X()), 0.1);

    // And the trimmed wall itself must differ from the no-flush control.
    EXPECT_LT(ShapeArea(flushWall.GetLoft()->Shape()), ShapeArea(controlWall.GetLoft()->Shape()));
}


TEST(TestFuselageFrame, CurvedPressureBulkheadFlushWithoutBoundaryThrows)
{
    const char* filename = "TestData/pressureBulkheadCurvedTangentFlush.xml";
    TiglHandleWrapper tiglHandle(filename, "");

    tigl::CCPACSConfigurationManager& manager = tigl::CCPACSConfigurationManager::GetInstance();
    tigl::CCPACSConfiguration& config = manager.GetConfiguration(tiglHandle);

    const tigl::CCPACSWallSegment& controlWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallTangentNoFlush");
    EXPECT_NE(controlWall.GetLoft()->Shape().IsNull(), true);

    const tigl::CCPACSWallSegment& flushWall =
        config.GetUIDManager().ResolveObject<tigl::CCPACSWallSegment>("WallTangentFlush");
    EXPECT_THROW(flushWall.GetLoft(), tigl::CTiglError);
    EXPECT_THROW(flushWall.GetCutPlanes(), tigl::CTiglError);
}
