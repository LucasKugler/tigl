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
#include "CCPACSFuselage.h"
#include "CCPACSEnginePosition.h"
#include "CNamedShape.h"
#include "CreateIfNotExists.h"
#include "CTiglError.h"
#include "CCPACSEngine.h"
#include "CCPACSEngines.h"
#include "CCPACSEngineNacelles.h"
#include "CCPACSEngineNacelleDefinition.h"
#include "CCPACSEngineNacelleSelection.h"

#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <TopExp_Explorer.hxx>

#include <array>
#include <string>

namespace {

int CountSolids(const PNamedShape& shape)
{
    if (!shape) {
        return 0;
    }

    int count = 0;
    for (TopExp_Explorer explorer(shape->Shape(), TopAbs_SOLID); explorer.More(); explorer.Next()) {
        ++count;
    }
    return count;
}

std::array<double, 6> Bounds(const TopoDS_Shape& shape)
{
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    Standard_Real xMin, yMin, zMin, xMax, yMax, zMax;
    box.Get(xMin, yMin, zMin, xMax, yMax, zMax);
    return {xMin, yMin, zMin, xMax, yMax, zMax};
}

std::array<double, 6> Bounds(const PNamedShape& shape)
{
    return Bounds(shape->Shape());
}

void ExpectTranslation(const std::array<double, 6>& original,
                       const std::array<double, 6>& transformed,
                       double dx, double dy, double dz)
{
    const std::array<double, 3> delta = {dx, dy, dz};
    for (size_t i = 0; i < original.size(); ++i) {
        EXPECT_NEAR(transformed[i], original[i] + delta[i % 3], 1e-8) << "bound index " << i;
    }
}

void ExpectLoftError(tigl::CCPACSEnginePosition& position, TiglReturnCode expectedCode)
{
    try {
        position.GetLoft();
        FAIL() << "Expected nacelle construction to fail for position " << position.GetUID();
    }
    catch (const tigl::CTiglError& error) {
        EXPECT_EQ(error.getCode(), expectedCode);
    }
}

class NacelleVariants : public ::testing::Test
{
protected:
    void SetUp() override
    {
        tixiHandle = -1;
        tiglHandle = -1;
        ASSERT_EQ(tixiOpenDocument("TestData/nacelleVariants.xml", &tixiHandle), SUCCESS);
        ASSERT_EQ(tiglOpenCPACSConfiguration(tixiHandle, "variantAircraft", &tiglHandle), TIGL_SUCCESS);
        config = &tigl::CCPACSConfigurationManager::GetInstance().GetConfiguration(tiglHandle);
    }

    void TearDown() override
    {
        if (tiglHandle >= 0) {
            EXPECT_EQ(tiglCloseCPACSConfiguration(tiglHandle), TIGL_SUCCESS);
        }
        if (tixiHandle >= 0) {
            EXPECT_EQ(tixiCloseDocument(tixiHandle), SUCCESS);
        }
    }

    tigl::CCPACSEnginePosition& Position(const std::string& uid)
    {
        return (*config->GetEnginePositions()).GetEnginePosition(uid);
    }

    TixiDocumentHandle tixiHandle = -1;
    TiglCPACSConfigurationHandle tiglHandle = -1;
    tigl::CCPACSConfiguration* config = nullptr;
};

TEST_F(NacelleVariants, ReusableReferencesBuild)
{
    EXPECT_EQ(CountSolids(Position("referenceMultiPosition").GetLoft()), 2);
    EXPECT_EQ(CountSolids(Position("referencePolarPosition").GetLoft()), 1);
    EXPECT_EQ(CountSolids(Position("referenceDirectPosition").GetLoft()), 1);
}

TEST_F(NacelleVariants, InlineSelectionsBuild)
{
    EXPECT_EQ(CountSolids(Position("inlinePolarPosition").GetLoft()), 1);
    EXPECT_EQ(CountSolids(Position("inlineMultiPosition").GetLoft()), 2);
}

TEST_F(NacelleVariants, DefaultInheritanceBuilds)
{
    EXPECT_EQ(CountSolids(Position("inheritVariantPosition").GetLoft()), 2);
    EXPECT_EQ(CountSolids(Position("inheritPolarPosition").GetLoft()), 1);
    EXPECT_EQ(CountSolids(Position("inheritMultiPosition").GetLoft()), 1);
    EXPECT_EQ(CountSolids(Position("inheritDirectPosition").GetLoft()), 1);
}

TEST_F(NacelleVariants, ShapeNamesUsePositionUID)
{
    const std::array<const char*, 9> uids = {
        "referenceMultiPosition", "referencePolarPosition", "inlinePolarPosition",
        "inlineMultiPosition", "inheritVariantPosition", "inheritPolarPosition",
        "inheritMultiPosition", "inheritDirectPosition", "referenceDirectPosition"
    };

    for (const char* uid : uids) {
        const PNamedShape shape = Position(uid).GetLoft();
        ASSERT_TRUE(shape) << uid;
        EXPECT_EQ(shape->Name(), uid);
    }
}

TEST_F(NacelleVariants, PositionsAreSeparatedAlongY)
{
    const std::array<const char*, 9> uids = {
        "referenceMultiPosition", "referencePolarPosition", "inlinePolarPosition",
        "inlineMultiPosition", "inheritVariantPosition", "inheritPolarPosition",
        "inheritMultiPosition", "inheritDirectPosition", "referenceDirectPosition"
    };
    const std::array<double, 9> expectedY = {4, 8, 12, 16, 20, 24, 28, 32, 36};

    for (size_t i = 0; i < uids.size(); ++i) {
        const auto bounds = Bounds(Position(uids[i]).GetLoft());
        const double centerY = (bounds[1] + bounds[4]) / 2.0;
        EXPECT_NEAR(centerY, expectedY[i], 1e-5) << uids[i];
    }
}

TEST_F(NacelleVariants, TransformationIsAppliedOnceAndSharedContextIsIsolated)
{
    auto& first = Position("referenceMultiPosition");
    auto& second = Position("inheritVariantPosition");

    const auto firstOriginal = Bounds(first.GetLoft());
    const auto secondOriginal = Bounds(second.GetLoft());
    const tigl::CTiglPoint firstStart = first.GetTranslation();
    const tigl::CTiglPoint secondStart = second.GetTranslation();
    ExpectTranslation(firstOriginal, secondOriginal,
                      secondStart.x - firstStart.x,
                      secondStart.y - firstStart.y,
                      secondStart.z - firstStart.z);

    first.GetTransformation().setTranslation(tigl::CTiglPoint(firstStart.x + 10, firstStart.y + 20, firstStart.z + 30));
    second.GetTransformation().setTranslation(tigl::CTiglPoint(secondStart.x - 4, secondStart.y - 5, secondStart.z - 6));

    ExpectTranslation(firstOriginal, Bounds(first.GetLoft()), 10, 20, 30);
    ExpectTranslation(secondOriginal, Bounds(second.GetLoft()), -4, -5, -6);

    // Force the first position to be rebuilt after the shared definition was
    // built in the second position's context.
    first.Invalidate();
    ExpectTranslation(firstOriginal, Bounds(first.GetLoft()), 10, 20, 30);
}

TEST_F(NacelleVariants, CrossEngineReferenceIsRejected)
{
    auto& position = Position("referencePolarPosition");
    ASSERT_TRUE(position.GetLoft());
    auto& selection = *position.GetNacelleSelection();
    selection.SetNacelleUID_choice1(std::string("directPolar_nacelle"));
    ExpectLoftError(position, TIGL_UID_ERROR);
}

TEST_F(NacelleVariants, UnknownReferenceIsRejected)
{
    auto& position = Position("referencePolarPosition");
    ASSERT_TRUE(position.GetLoft());
    auto& selection = *position.GetNacelleSelection();
    selection.SetNacelleUID_choice1(std::string("missingNacelle"));
    ExpectLoftError(position, TIGL_UID_ERROR);
}

TEST_F(NacelleVariants, MultipleChoicesAreRejected)
{
    auto& position = Position("referenceMultiPosition");
    ASSERT_TRUE(position.GetLoft());
    auto& selection = *position.GetNacelleSelection();
    selection.GetPolarNacelle_choice2(tigl::CreateIfNotExistsTag());
    EXPECT_FALSE(selection.ValidateChoices());
    ExpectLoftError(position, TIGL_XML_ERROR);
}

TEST_F(NacelleVariants, EmptySelectionIsRejected)
{
    auto& position = Position("referenceMultiPosition");
    ASSERT_TRUE(position.GetLoft());
    position.RemoveNacelleSelection();
    position.GetNacelleSelection(tigl::CreateIfNotExistsTag());
    ExpectLoftError(position, TIGL_XML_ERROR);
}

TEST_F(NacelleVariants, VariantCollectionDoesNotImplicitlySelectDefault)
{
    auto& position = Position("inheritVariantPosition");
    ASSERT_TRUE(position.GetLoft());
    config->GetEngine("variantEngine").RemoveDefaultNacelle();
    EXPECT_FALSE(position.GetLoft());
}

TEST_F(NacelleVariants, DirectNacelleRemovalInvalidatesLoft)
{
    auto& position = Position("inheritDirectPosition");
    ASSERT_TRUE(position.GetLoft());
    config->GetEngine("directPolarEngine").RemoveNacelle();
    EXPECT_FALSE(position.GetLoft());
}

TEST_F(NacelleVariants, DirectNacelleReplacementInvalidatesLoft)
{
    auto& position = Position("inheritDirectPosition");
    ASSERT_TRUE(position.GetLoft());
    auto& engine = config->GetEngine("directPolarEngine");
    engine.RemoveNacelle();
    engine.GetNacelle(tigl::CreateIfNotExistsTag());
    ExpectLoftError(position, TIGL_ERROR);
}

TEST_F(NacelleVariants, EngineCollectionReplacementInvalidatesLoft)
{
    auto& position = Position("inheritDirectPosition");
    auto& engines = *config->GetEngines();
    auto& oldEngine = engines.GetEngine("directPolarEngine");
    ASSERT_TRUE(position.GetLoft());

    engines.RemoveEngine(oldEngine);
    auto& replacement = engines.AddEngine();
    replacement.SetUID("directPolarEngine");
    replacement.SetName("replacement");
    replacement.GetNacelle(tigl::CreateIfNotExistsTag());
    ExpectLoftError(position, TIGL_ERROR);
}

TEST_F(NacelleVariants, DefinitionCollectionReplacementInvalidatesLoft)
{
    auto& position = Position("referenceMultiPosition");
    auto& engine = config->GetEngine("variantEngine");
    auto& definitions = *engine.GetNacelles();
    auto& oldDefinition = definitions.GetNacelle("standardMulti");
    auto& selection = *position.GetNacelleSelection();
    ASSERT_TRUE(selection.ValidateChoices());
    ASSERT_TRUE(position.GetLoft());

    definitions.RemoveNacelle(oldDefinition);
    auto& replacement = definitions.AddNacelle();
    replacement.SetUID("standardMulti");
    replacement.SetName("replacement");
    replacement.GetMultiSectionNacelle_choice2(tigl::CreateIfNotExistsTag());
    EXPECT_FALSE(position.GetLoft());
}

TEST_F(NacelleVariants, InlineGeometryReplacementInvalidatesLoft)
{
    auto& position = Position("inlineMultiPosition");
    ASSERT_TRUE(position.GetLoft());
    auto& selection = *position.GetNacelleSelection();
    selection.RemoveMultiSectionNacelle_choice3();
    selection.GetMultiSectionNacelle_choice3(tigl::CreateIfNotExistsTag());
    EXPECT_FALSE(position.GetLoft());
}

TEST_F(NacelleVariants, BoundingBoxValidatesCurrentSelection)
{
    auto& position = Position("referencePolarPosition");
    ASSERT_TRUE(position.GetLoft());
    auto& selection = *position.GetNacelleSelection();
    selection.SetNacelleUID_choice1(std::string("missingNacelle"));

    try {
        (void)position.GetBoundingBox();
        FAIL() << "Expected bounding-box construction to reject the missing nacelle UID";
    }
    catch (const tigl::CTiglError& error) {
        EXPECT_EQ(error.getCode(), TIGL_UID_ERROR);
    }
}

TEST_F(NacelleVariants, ExplicitInheritedAndDisabledSymmetry)
{
    auto& position = Position("referenceMultiPosition");
    ASSERT_EQ(position.GetSymmetryAxis(), TIGL_X_Z_PLANE);
    ASSERT_TRUE(position.GetMirroredLoft());
    EXPECT_EQ(CountSolids(position.GetMirroredLoft()), 2);

    position.SetSymmetryAxis(TIGL_NO_SYMMETRY);
    EXPECT_EQ(position.GetSymmetryAxis(), TIGL_NO_SYMMETRY);
    EXPECT_FALSE(position.GetMirroredLoft());

    auto& parent = config->GetUIDManager().ResolveObject<tigl::CCPACSFuselage>("parentFuselage");
    parent.SetSymmetryAxis(TIGL_X_Z_PLANE);
    position.SetSymmetry(boost::optional<TiglSymmetryAxis>());
    EXPECT_EQ(position.GetSymmetryAxis(), TIGL_X_Z_PLANE);
    EXPECT_TRUE(position.GetMirroredLoft());
}

TEST_F(NacelleVariants, WriteRoundTripPreservesVariants)
{
    config->WriteCPACS(config->GetUID());
    ASSERT_EQ(tixiSaveDocument(tixiHandle, "TestData/Output/nacelleVariantsSaved.xml"), SUCCESS);
    ASSERT_EQ(tiglCloseCPACSConfiguration(tiglHandle), TIGL_SUCCESS);
    tiglHandle = -1;
    ASSERT_EQ(tixiCloseDocument(tixiHandle), SUCCESS);
    tixiHandle = -1;

    TiglHandleWrapper reopened("TestData/Output/nacelleVariantsSaved.xml", "variantAircraft");
    auto& reopenedConfig = tigl::CCPACSConfigurationManager::GetInstance().GetConfiguration(reopened);
    ASSERT_TRUE(reopenedConfig.GetEngine("variantEngine").GetNacelles());
    ASSERT_TRUE(reopenedConfig.GetEngine("variantEngine").GetDefaultNacelle());

    auto& positions = *reopenedConfig.GetEnginePositions();
    EXPECT_EQ(CountSolids(positions.GetEnginePosition("referenceMultiPosition").GetLoft()), 2);
    EXPECT_EQ(CountSolids(positions.GetEnginePosition("referenceDirectPosition").GetLoft()), 1);
    EXPECT_EQ(CountSolids(positions.GetEnginePosition("inlineMultiPosition").GetLoft()), 2);
}

TEST(NacelleVariantsStandalone, GuideLoftFailureRaisesErrorInsteadOfCrashing)
{
    TixiDocumentHandle tixiHandle = -1;
    TiglCPACSConfigurationHandle tiglHandle = -1;
    ASSERT_EQ(tixiOpenDocument("TestData/nacelleVariants.xml", &tixiHandle), SUCCESS);

    // Leave only one guide in the first GA9 body. A single guide does not
    // form closed loft cells, exercising the OpenCASCADE failure path.
    const std::string shapePath =
        "/cpacs/vehicles/engines/engine[@uID='variantEngine']/nacelles/nacelle[@uID='standardMulti']"
        "/multiSectionNacelle/multiSegmentShapes/multiSegmentShape[1]";
    const std::string firstSegmentGuides = shapePath + "/segments/segment[1]/guideCurves";
    for (int index = 4; index >= 2; --index) {
        const std::string path = firstSegmentGuides + "/guideCurve[" + std::to_string(index) + "]";
        ASSERT_EQ(tixiRemoveElement(tixiHandle, path.c_str()), SUCCESS);
    }
    const std::string secondSegmentGuides = shapePath + "/segments/segment[2]/guideCurves";
    ASSERT_EQ(tixiRemoveElement(tixiHandle, secondSegmentGuides.c_str()), SUCCESS);

    ASSERT_EQ(tiglOpenCPACSConfiguration(tixiHandle, "variantAircraft", &tiglHandle), TIGL_SUCCESS);
    auto& config = tigl::CCPACSConfigurationManager::GetInstance().GetConfiguration(tiglHandle);
    auto& position = (*config.GetEnginePositions()).GetEnginePosition("referenceMultiPosition");
    ExpectLoftError(position, TIGL_ERROR);

    EXPECT_EQ(tiglCloseCPACSConfiguration(tiglHandle), TIGL_SUCCESS);
    EXPECT_EQ(tixiCloseDocument(tixiHandle), SUCCESS);
}

} // namespace
