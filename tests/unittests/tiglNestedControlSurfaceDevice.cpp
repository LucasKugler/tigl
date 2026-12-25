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
#include "CCPACSConfiguration.h"
#include "CCPACSControlSurfaces.h"
#include "CCPACSTrailingEdgeDevice.h"
#include "CCPACSWing.h"
#include "CCPACSWingComponentSegment.h"
#include "CNamedShape.h"
#include "CTiglError.h"
#include "CreateIfNotExists.h"
#include "ListPNamedShape.h"
#include "generated/CPACSContourReference.h"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_XYZ.hxx>

#include <memory>
#include <string>

namespace
{
double ShapeVolume(const TopoDS_Shape& shape)
{
    GProp_GProps props;
    BRepGProp::VolumeProperties(shape, props);
    return props.Mass();
}

void ExpectTransformedPointEqual(const gp_Pnt& point, const gp_Trsf& actualTransform,
                                 const gp_Trsf& expectedTransform, double tolerance = 1e-7)
{
    const gp_Pnt actual   = point.Transformed(actualTransform);
    const gp_Pnt expected = point.Transformed(expectedTransform);
    EXPECT_NEAR(0., actual.Distance(expected), tolerance)
        << "actual point: (" << actual.X() << ", " << actual.Y() << ", " << actual.Z() << ")"
        << ", expected point: (" << expected.X() << ", " << expected.Y() << ", " << expected.Z() << ")";
}

gp_Pnt SamplePoint(const tigl::CCPACSTrailingEdgeDevice& child)
{
    const gp_Pnt inner = child.GetInnerHingePoint();
    const gp_Pnt outer = child.GetOuterHingePoint();
    const gp_Pnt middle(inner.XYZ() * 0.5 + outer.XYZ() * 0.5);

    // Stay away from both hinge lines so that rotations and translations are observable.
    return gp_Pnt(middle.XYZ() + gp_XYZ(0.05, 0., 0.02));
}
} // namespace

class TiglNestedControlSurfaceDevice : public ::testing::Test
{
protected:
    void SetUp() override
    {
        tixiHandle = -1;
        ASSERT_EQ(SUCCESS, tixiOpenDocument("TestData/bugs/1242/nested_flaps.xml", &tixiHandle));

        config = std::make_unique<tigl::CCPACSConfiguration>(tixiHandle);
        ASSERT_NO_THROW(config->ReadCPACS("Cpacs2Test"));
    }

    void TearDown() override
    {
        config.reset();
        if (tixiHandle >= 0) {
            EXPECT_EQ(SUCCESS, tixiCloseDocument(tixiHandle));
            tixiHandle = -1;
        }
    }

    tigl::CCPACSWing& Wing()
    {
        return config->GetWing(1);
    }

    tigl::CCPACSControlSurfaces& ControlSurfaces()
    {
        auto& componentSegment = static_cast<tigl::CCPACSWingComponentSegment&>(Wing().GetComponentSegment(1));
        return *componentSegment.GetControlSurfaces();
    }

    tigl::CCPACSTrailingEdgeDevice& ParentDevice()
    {
        return ControlSurfaces().GetTrailingEdgeDevices()->GetTrailingEdgeDevice("Elevator");
    }

    tigl::CCPACSTrailingEdgeDevice& ChildDevice()
    {
        return ControlSurfaces().GetTrailingEdgeDevices()->GetTrailingEdgeDevice("FlapOuter");
    }

    tigl::CCPACSTrailingEdgeDevice& GrandchildDevice()
    {
        return ControlSurfaces().GetTrailingEdgeDevices()->GetTrailingEdgeDevice("FlapTip");
    }

private:
    TixiDocumentHandle tixiHandle = -1;
    std::unique_ptr<tigl::CCPACSConfiguration> config;
};

TEST_F(TiglNestedControlSurfaceDevice, NeutralNestedDevicesHaveDisjointShapes)
{
    auto& parent = ParentDevice();
    auto& child  = ChildDevice();
    ASSERT_EQ("Elevator", child.GetParentUID());

    const auto parentShape = parent.GetFlapShape();
    const auto childShape  = child.GetFlapShape();
    ASSERT_TRUE(parentShape != nullptr);
    ASSERT_TRUE(childShape != nullptr);

    const double parentVolume = ShapeVolume(parentShape->Shape());
    ASSERT_GT(parentVolume, 0.);
    ASSERT_GT(ShapeVolume(childShape->Shape()), 0.);

    BRepAlgoAPI_Common common(parentShape->Shape(), childShape->Shape());
    ASSERT_TRUE(common.IsDone());
    EXPECT_NEAR(0., ShapeVolume(common.Shape()), 1e-8 * parentVolume);

    const auto grandchildShape = GrandchildDevice().GetFlapShape();
    ASSERT_TRUE(grandchildShape != nullptr);
    BRepAlgoAPI_Common nestedCommon(childShape->Shape(), grandchildShape->Shape());
    ASSERT_TRUE(nestedCommon.IsDone());
    EXPECT_NEAR(0., ShapeVolume(nestedCommon.Shape()), 1e-8 * ShapeVolume(childShape->Shape()));

    BRepAlgoAPI_Common ancestorCommon(parentShape->Shape(), grandchildShape->Shape());
    ASSERT_TRUE(ancestorCommon.IsDone());
    EXPECT_NEAR(0., ShapeVolume(ancestorCommon.Shape()), 1e-8 * parentVolume);

    EXPECT_EQ("Elevator", parentShape->Name());
    EXPECT_GT(parentShape->GetFaceCount(), 0u);
}

TEST_F(TiglNestedControlSurfaceDevice, BooleanCutsPreserveShapeType)
{
    auto& parent = ParentDevice();
    auto& child = ChildDevice();

    const auto uncutParent = parent.GetOuterShape().GetLoft(Wing().GetWingCleanShape(),
                                                            parent.GetNormalOfControlSurfaceDevice());
    const auto uncutChild = child.GetOuterShape().GetLoft(Wing().GetWingCleanShape(),
                                                           child.GetNormalOfControlSurfaceDevice());
    ASSERT_TRUE(uncutParent != nullptr);
    ASSERT_TRUE(uncutChild != nullptr);

    const auto parentShape = parent.GetFlapShape();
    const auto childShape = child.GetFlapShape();
    ASSERT_TRUE(parentShape != nullptr);
    ASSERT_TRUE(childShape != nullptr);
    EXPECT_EQ(uncutParent->Shape().ShapeType(), parentShape->Shape().ShapeType());
    EXPECT_EQ(uncutChild->Shape().ShapeType(), childShape->Shape().ShapeType());

    EXPECT_TRUE(BRepCheck_Analyzer(parentShape->Shape()).IsValid());
    EXPECT_TRUE(BRepCheck_Analyzer(childShape->Shape()).IsValid());
}

TEST_F(TiglNestedControlSurfaceDevice, SplitParentProducesValidCompound)
{
    auto& parent = ParentDevice();
    auto& child = ChildDevice();

    const auto makeAirfoilBorder = [](auto& border) {
        auto& airfoil = border.GetAirfoil(tigl::CreateIfNotExists);
        airfoil.SetAirfoilUID("NACA0012");
        airfoil.SetScalY(1.0);
        airfoil.SetScalZ(1.0);
    };
    makeAirfoilBorder(parent.GetOuterShape().GetInnerBorder());
    makeAirfoilBorder(parent.GetOuterShape().GetOuterBorder());

    const auto makeFullChordBand = [](auto& border, double eta) {
        border.GetEtaLE().SetEta(eta);
        border.GetEtaTE().value().SetEta(eta);
        border.GetXsiLE().SetXsi(0.0);
        border.RemoveLeadingEdgeShape();
    };
    makeFullChordBand(child.GetOuterShape().GetInnerBorder(), 0.4);
    makeFullChordBand(child.GetOuterShape().GetOuterBorder(), 0.6);

    const auto uncutParent = parent.GetOuterShape().GetLoft(Wing().GetWingCleanShape(),
                                                            parent.GetNormalOfControlSurfaceDevice());
    ASSERT_TRUE(uncutParent != nullptr);
    ASSERT_EQ(TopAbs_SOLID, uncutParent->Shape().ShapeType());

    const auto splitParent = parent.GetFlapShape();
    ASSERT_TRUE(splitParent != nullptr);
    EXPECT_EQ(TopAbs_COMPOUND, splitParent->Shape().ShapeType());
    EXPECT_TRUE(BRepCheck_Analyzer(splitParent->Shape()).IsValid());

    TopTools_IndexedMapOfShape solids;
    TopExp::MapShapes(splitParent->Shape(), TopAbs_SOLID, solids);
    EXPECT_EQ(2, solids.Extent());
}

TEST_F(TiglNestedControlSurfaceDevice, TransformedNestedDevicesRemainDisjoint)
{
    auto& parent = ParentDevice();
    auto& child = ChildDevice();
    parent.SetControlParameter(1.);
    child.SetControlParameter(0.);

    const auto parentShape = parent.GetTransformedFlapShape();
    const auto childShape = child.GetTransformedFlapShape();
    ASSERT_TRUE(parentShape != nullptr);
    ASSERT_TRUE(childShape != nullptr);

    BRepAlgoAPI_Common common(parentShape->Shape(), childShape->Shape());
    ASSERT_TRUE(common.IsDone());
    EXPECT_NEAR(0., ShapeVolume(common.Shape()), 1e-8 * ShapeVolume(parentShape->Shape()));
}

TEST_F(TiglNestedControlSurfaceDevice, WingAndGroupedShapesBuild)
{
    const TopoDS_Shape wingWithCutouts = Wing().GetLoftWithCutouts();
    EXPECT_EQ(TopAbs_SOLID, wingWithCutouts.ShapeType());

    ListPNamedShape flapShapes;
    ControlSurfaces().GetFlapsShapes(flapShapes);
    ASSERT_EQ(3u, flapShapes.size());
    for (const auto& shape : flapShapes) {
        EXPECT_TRUE(shape != nullptr);
    }

    Wing().SetBuildFlaps(true);
    EXPECT_NO_THROW(Wing().GetLoft());
}

TEST_F(TiglNestedControlSurfaceDevice, NeutralChildUsesParentTransform)
{
    auto& parent = ParentDevice();
    auto& child  = ChildDevice();
    child.SetControlParameter(0.);
    parent.SetControlParameter(1.);

    const gp_Pnt sample = SamplePoint(child);
    ASSERT_GT(sample.Distance(parent.GetInnerHingePoint()), 1e-3);
    ExpectTransformedPointEqual(sample, child.GetFlapTransform(), parent.GetFlapTransform());
}

TEST_F(TiglNestedControlSurfaceDevice, ChildDeflectionIsPreservedWhenParentIsNeutral)
{
    auto& parent = ParentDevice();
    auto& child = ChildDevice();
    parent.SetControlParameter(0.);
    child.SetControlParameter(1.);

    const gp_Trsf own = child.GetPath().GetSteps().GetTransformation(
        child.GetControlParameter(), child.GetInnerHingePoint(), child.GetOuterHingePoint());
    ExpectTransformedPointEqual(SamplePoint(child), child.GetFlapTransform(), own);
}

TEST_F(TiglNestedControlSurfaceDevice, NestedTransformsAreComposedParentThenOwn)
{
    auto& parent = ParentDevice();
    auto& child  = ChildDevice();
    parent.SetControlParameter(1.);
    child.SetControlParameter(1.);

    const gp_Trsf own = child.GetPath().GetSteps().GetTransformation(
        child.GetControlParameter(), child.GetInnerHingePoint(), child.GetOuterHingePoint());
    const gp_Trsf expected = parent.GetFlapTransform() * own;

    ExpectTransformedPointEqual(SamplePoint(child), child.GetFlapTransform(), expected);
}

TEST_F(TiglNestedControlSurfaceDevice, NeutralGrandchildUsesAllAncestorTransforms)
{
    auto& parent = ParentDevice();
    auto& child = ChildDevice();
    auto& grandchild = GrandchildDevice();
    parent.SetControlParameter(1.);
    child.SetControlParameter(1.);
    grandchild.SetControlParameter(0.);

    ExpectTransformedPointEqual(SamplePoint(grandchild), grandchild.GetFlapTransform(), child.GetFlapTransform());
}

TEST_F(TiglNestedControlSurfaceDevice, ReparentingInvalidatesGeometryCaches)
{
    auto& parent = ParentDevice();
    auto& child = ChildDevice();

    child.SetParentUID("WING_CS1");
    const auto uncutParent = parent.GetFlapShape();
    const auto rootChild = child.GetFlapShape();
    ASSERT_TRUE(uncutParent != nullptr);
    ASSERT_TRUE(rootChild != nullptr);

    BRepAlgoAPI_Common overlap(uncutParent->Shape(), rootChild->Shape());
    ASSERT_TRUE(overlap.IsDone());
    EXPECT_GT(ShapeVolume(overlap.Shape()), 1e-12);

    ListPNamedShape rootCutouts;
    ControlSurfaces().GetControlSurfaceCutOutShapes(rootCutouts);
    EXPECT_EQ(2u, rootCutouts.size());

    child.SetParentUID(parent.GetUID());
    const auto recutParent = parent.GetFlapShape();
    const auto nestedChild = child.GetFlapShape();
    ASSERT_TRUE(recutParent != nullptr);
    ASSERT_TRUE(nestedChild != nullptr);

    BRepAlgoAPI_Common disjoint(recutParent->Shape(), nestedChild->Shape());
    ASSERT_TRUE(disjoint.IsDone());
    EXPECT_NEAR(0., ShapeVolume(disjoint.Shape()), 1e-8 * ShapeVolume(recutParent->Shape()));

    rootCutouts.clear();
    ControlSurfaces().GetControlSurfaceCutOutShapes(rootCutouts);
    EXPECT_EQ(1u, rootCutouts.size());
}

TEST_F(TiglNestedControlSurfaceDevice, CachedShapesValidateHierarchyAfterReparenting)
{
    auto& parent = ParentDevice();
    auto& child = ChildDevice();
    auto& grandchild = GrandchildDevice();

    ASSERT_TRUE(child.GetFlapShape() != nullptr);
    ASSERT_TRUE(child.GetLoft() != nullptr);
    ASSERT_TRUE(child.GetCutOutShape() != nullptr);

    parent.SetParentUID(grandchild.GetUID());

    EXPECT_THROW(child.GetFlapShape(), tigl::CTiglError);
    EXPECT_THROW(child.GetLoft(), tigl::CTiglError);
    EXPECT_THROW(child.GetCutOutShape(), tigl::CTiglError);
}

TEST_F(TiglNestedControlSurfaceDevice, SelfParentingCanBeRepaired)
{
    auto& child = ChildDevice();
    const std::string originalParent = child.GetParentUID();

    EXPECT_THROW(child.SetParentUID(child.GetUID()), tigl::CTiglError);
    EXPECT_EQ(originalParent, child.GetParentUID());

    EXPECT_NO_THROW(child.SetParentUID("WING_CS1"));
    EXPECT_EQ("WING_CS1", child.GetParentUID());
    EXPECT_NO_THROW(child.GetFlapTransform());
}

TEST_F(TiglNestedControlSurfaceDevice, CyclicParentHierarchyThrows)
{
    auto& parent = ParentDevice();
    auto& child = ChildDevice();
    parent.SetParentUID(child.GetUID());

    EXPECT_THROW(child.GetFlapTransform(), tigl::CTiglError);
    EXPECT_THROW(parent.GetFlapShape(), tigl::CTiglError);

    ListPNamedShape cutOutShapes;
    EXPECT_THROW(ControlSurfaces().GetControlSurfaceCutOutShapes(cutOutShapes), tigl::CTiglError);
}

TEST_F(TiglNestedControlSurfaceDevice, OnlyRootDeviceContributesWingCutOut)
{
    ListPNamedShape cutOutShapes;
    ASSERT_NO_THROW(ControlSurfaces().GetControlSurfaceCutOutShapes(cutOutShapes));

    ASSERT_EQ(1u, cutOutShapes.size());
    ASSERT_TRUE(cutOutShapes.front() != nullptr);
    EXPECT_GT(ShapeVolume(cutOutShapes.front()->Shape()), 0.);
}
