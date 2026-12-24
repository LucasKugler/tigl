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

#include "test.h"
#include "tigl.h"

#include "CCPACSConfiguration.h"
#include "CCPACSConfigurationManager.h"
#include "CCPACSEnginePosition.h"
#include "CCPACSFuselage.h"
#include "CNamedShape.h"
#include "generated/CPACSEngineMultiSectionNacelleGeometry.h"
#include "CCPACSEngineNacelleSelection.h"
#include "generated/CPACSMultiSegmentShape.h"
#include "generated/CPACSMultiSegmentShapes.h"

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Solid.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace {

std::array<double, 6> Bounds(const TopoDS_Shape& shape)
{
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    Standard_Real xMin, yMin, zMin, xMax, yMax, zMax;
    box.Get(xMin, yMin, zMin, xMax, yMax, zMax);
    return {xMin, yMin, zMin, xMax, yMax, zMax};
}

std::vector<TopoDS_Solid> Solids(const PNamedShape& shape)
{
    std::vector<TopoDS_Solid> solids;
    if (!shape) {
        return solids;
    }

    for (TopExp_Explorer explorer(shape->Shape(), TopAbs_SOLID); explorer.More(); explorer.Next()) {
        solids.push_back(TopoDS::Solid(explorer.Current()));
    }
    return solids;
}

double Volume(const TopoDS_Shape& shape)
{
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties);
    return properties.Mass();
}

double Area(const TopoDS_Shape& shape)
{
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(shape, properties);
    return properties.Mass();
}

void ExpectSameGeometry(const TopoDS_Shape& original, const TopoDS_Shape& converted)
{
    const auto originalBounds = Bounds(original);
    const auto convertedBounds = Bounds(converted);
    for (size_t i = 0; i < originalBounds.size(); ++i) {
        EXPECT_NEAR(originalBounds[i], convertedBounds[i], 1e-5) << "bound index " << i;
    }

    const double originalVolume = Volume(original);
    const double convertedVolume = Volume(converted);
    EXPECT_NEAR(originalVolume, convertedVolume, 1e-6 * std::max(1.0, std::abs(originalVolume)));

    const double originalArea = Area(original);
    const double convertedArea = Area(converted);
    EXPECT_NEAR(originalArea, convertedArea, 1e-6 * std::max(1.0, std::abs(originalArea)));
}

class GA9NacelleComparison : public ::testing::Test
{
protected:
    void SetUp() override
    {
        originalTixi = convertedTixi = -1;
        originalTigl = convertedTigl = -1;

        ASSERT_EQ(tixiOpenDocument("TestData/ga9_nacelle_original.xml", &originalTixi), SUCCESS);
        ASSERT_EQ(tiglOpenCPACSConfiguration(originalTixi, "AircraftModel", &originalTigl), TIGL_SUCCESS);
        originalConfig = &tigl::CCPACSConfigurationManager::GetInstance().GetConfiguration(originalTigl);

        ASSERT_EQ(tixiOpenDocument("TestData/ga9_nacelle_converted.xml", &convertedTixi), SUCCESS);
        ASSERT_EQ(tiglOpenCPACSConfiguration(convertedTixi, "AircraftModel", &convertedTigl), TIGL_SUCCESS);
        convertedConfig = &tigl::CCPACSConfigurationManager::GetInstance().GetConfiguration(convertedTigl);
    }

    void TearDown() override
    {
        if (originalTigl >= 0) {
            EXPECT_EQ(tiglCloseCPACSConfiguration(originalTigl), TIGL_SUCCESS);
        }
        if (convertedTigl >= 0) {
            EXPECT_EQ(tiglCloseCPACSConfiguration(convertedTigl), TIGL_SUCCESS);
        }
        if (originalTixi >= 0) {
            EXPECT_EQ(tixiCloseDocument(originalTixi), SUCCESS);
        }
        if (convertedTixi >= 0) {
            EXPECT_EQ(tixiCloseDocument(convertedTixi), SUCCESS);
        }
    }

    TixiDocumentHandle originalTixi = -1;
    TixiDocumentHandle convertedTixi = -1;
    TiglCPACSConfigurationHandle originalTigl = -1;
    TiglCPACSConfigurationHandle convertedTigl = -1;
    tigl::CCPACSConfiguration* originalConfig = nullptr;
    tigl::CCPACSConfiguration* convertedConfig = nullptr;
};

TEST_F(GA9NacelleComparison, ConvertedBodiesMatchPseudoFuselages)
{
    auto& position = (*convertedConfig->GetEnginePositions()).GetEnginePosition("engine12");
    const PNamedShape converted = position.GetLoft();
    ASSERT_TRUE(converted);
    EXPECT_EQ(converted->Name(), "engine12");

    const auto convertedSolids = Solids(converted);
    ASSERT_EQ(convertedSolids.size(), 2);

    ExpectSameGeometry(originalConfig->GetFuselage("engine12").GetLoft()->Shape(), convertedSolids[0]);
    ExpectSameGeometry(originalConfig->GetFuselage("engine12_spinner_shape").GetLoft()->Shape(), convertedSolids[1]);
}

TEST_F(GA9NacelleComparison, ParentWingHasSpanAndThickness)
{
    const PNamedShape originalWing = originalConfig->GetWing("wing").GetLoft();
    const PNamedShape convertedWing = convertedConfig->GetWing("wing").GetLoft();
    ASSERT_TRUE(originalWing);
    ASSERT_TRUE(convertedWing);

    ExpectSameGeometry(originalWing->Shape(), convertedWing->Shape());
    const auto bounds = Bounds(convertedWing->Shape());
    EXPECT_GT(bounds[4] - bounds[1], 1.0) << "wing span in y";
    EXPECT_GT(bounds[5] - bounds[2], 0.01) << "wing thickness in z";
}

TEST_F(GA9NacelleComparison, MirroredBodiesMatchPseudoFuselages)
{
    auto& position = (*convertedConfig->GetEnginePositions()).GetEnginePosition("engine12");
    const PNamedShape converted = position.GetMirroredLoft();
    ASSERT_TRUE(converted);

    const auto convertedSolids = Solids(converted);
    ASSERT_EQ(convertedSolids.size(), 2);

    ExpectSameGeometry(originalConfig->GetFuselage("engine12").GetMirroredLoft()->Shape(), convertedSolids[0]);
    ExpectSameGeometry(originalConfig->GetFuselage("engine12_spinner_shape").GetMirroredLoft()->Shape(), convertedSolids[1]);
}

TEST_F(GA9NacelleComparison, PositioningsAndLandingGearReferenceArePreserved)
{
    auto& position = (*convertedConfig->GetEnginePositions()).GetEnginePosition("engine12");
    ASSERT_TRUE(position.GetLoft());

    auto& selection = *position.GetNacelleSelection();
    auto& multiSection = *selection.GetMultiSectionNacelle_choice3();
    auto& shapes = multiSection.GetMultiSegmentShapes();
    ASSERT_EQ(shapes.GetMultiSegmentShapeCount(), 2);

    ASSERT_TRUE(shapes.GetMultiSegmentShape(1).GetPositionings());
    ASSERT_TRUE(shapes.GetMultiSegmentShape(2).GetPositionings());
    EXPECT_EQ(shapes.GetMultiSegmentShape(1).GetPositionings()->GetPositioningCount(), 3);
    EXPECT_EQ(shapes.GetMultiSegmentShape(2).GetPositionings()->GetPositioningCount(), 3);

    char* parentUID = nullptr;
    ASSERT_EQ(tixiGetTextElement(convertedTixi,
                                 "/cpacs/vehicles/aircraft/model/landingGears/landingGear[@uID='mainGear']/parentUID",
                                 &parentUID),
              SUCCESS);
    ASSERT_TRUE(parentUID);
    EXPECT_STREQ(parentUID, "engine12");
}

} // namespace
