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
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <gp_Lin.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <cmath>

#include "CNamedShape.h"
#include "PNamedShape.h"
#include "CCPACSConfigurationManager.h"
#include "CCPACSConfiguration.h"
#include "CCPACSFrame.h"
#include "CCPACSPressureBulkhead.h"
#include "CCPACSPressureBulkheadAssemblyPosition.h"
#include "CCPACSFuselage.h"
#include "CCPACSWallPosition.h"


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
