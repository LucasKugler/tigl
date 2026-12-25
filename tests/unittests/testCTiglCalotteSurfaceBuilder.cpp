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

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Geom_Surface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Circ.hxx>

#include <cmath>
#include <vector>

#include "CTiglCalotteSurfaceBuilder.h"
#include "CTiglError.h"
#include "CTiglTransformation.h"
#include "tiglcommonfunctions.h"

namespace
{

constexpr double TOL = 1.e-6;

TopoDS_Wire CircleWire(double radius = 1.0, bool quartered = false)
{
    const gp_Circ circle(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), radius);
    BRepBuilderAPI_MakeWire wireMaker;
    if (quartered) {
        for (int i = 0; i < 4; ++i) {
            const double u1 = i * M_PI / 2.0;
            const double u2 = (i + 1) * M_PI / 2.0;
            wireMaker.Add(BRepBuilderAPI_MakeEdge(circle, u1, u2).Edge());
        }
    }
    else {
        wireMaker.Add(BRepBuilderAPI_MakeEdge(circle).Edge());
    }
    return wireMaker.Wire();
}

gp_Pln FramePlane()
{
    return gp_Pln(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
}

struct FrameProperties
{
    gp_Pnt center;
    double radius;
};

FrameProperties GetFrameProperties(const TopoDS_Wire& wire)
{
    const TopoDS_Face face = BRepBuilderAPI_MakeFace(FramePlane(), wire).Face();
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(face, properties);
    return {properties.CentreOfMass(), std::sqrt(std::abs(properties.Mass()) / M_PI)};
}

double DistanceToShape(const gp_Pnt& point, const TopoDS_Shape& shape)
{
    BRepExtrema_DistShapeShape distance(BRepBuilderAPI_MakeVertex(point).Vertex(), shape);
    EXPECT_TRUE(distance.IsDone());
    return distance.Value();
}

void ExpectBoundaryAndDepth(const TopoDS_Wire& wire, const TopoDS_Shape& shape, double depth)
{
    ASSERT_TRUE(BRepCheck_Analyzer(shape).IsValid());
    ASSERT_EQ(shape.ShapeType(), TopAbs_SHELL);
    int shellCount = 0;
    for (TopExp_Explorer explorer(shape, TopAbs_SHELL); explorer.More(); explorer.Next()) {
        ++shellCount;
    }
    ASSERT_EQ(shellCount, 1);

    const FrameProperties properties = GetFrameProperties(wire);
    const gp_Pnt apex = properties.center.Translated(gp_Vec(1.0, 0.0, 0.0) * depth);
    EXPECT_NEAR(DistanceToShape(apex, shape), 0.0, TOL);

    Bnd_Box box;
    BRepBndLib::AddOptimal(shape, box);
    EXPECT_NEAR(box.CornerMin().X(), 0.0, TOL);
    EXPECT_NEAR(box.CornerMax().X(), depth, TOL);

    const TopoDS_Shape section = BRepAlgoAPI_Section(shape, BRepBuilderAPI_MakeFace(FramePlane()).Face()).Shape();
    for (BRepTools_WireExplorer explorer(wire); explorer.More(); explorer.Next()) {
        const BRepAdaptor_Curve curve(explorer.Current());
        for (int i = 0; i <= 8; ++i) {
            const double parameter = curve.FirstParameter() +
                                     (curve.LastParameter() - curve.FirstParameter()) * i / 8.0;
            EXPECT_NEAR(DistanceToShape(curve.Value(parameter), section), 0.0, TOL);
        }
    }

    for (TopExp_Explorer explorer(section, TopAbs_EDGE); explorer.More(); explorer.Next()) {
        const BRepAdaptor_Curve curve(TopoDS::Edge(explorer.Current()));
        for (int i = 0; i <= 8; ++i) {
            const double parameter = curve.FirstParameter() +
                                     (curve.LastParameter() - curve.FirstParameter()) * i / 8.0;
            EXPECT_NEAR(DistanceToShape(curve.Value(parameter), wire), 0.0, 10.0 * TOL);
        }
    }

    GProp_GProps sectionProperties;
    BRepGProp::LinearProperties(section, sectionProperties);
    // The section algorithm approximates intersection curves. The bidirectional
    // sample checks above are the precise boundary assertions; this length check
    // additionally guards against missing or extra loops.
    EXPECT_NEAR(sectionProperties.Mass(), GetLength(wire), 1.e-3 * GetLength(wire));
}

void ExpectSphere(const TopoDS_Shape& shape, const FrameProperties& frame, double depth)
{
    const double sphereRadius = (frame.radius * frame.radius + depth * depth) / (2.0 * depth);
    const gp_Pnt sphereCenter = frame.center.Translated(gp_Vec(1.0, 0.0, 0.0) * (depth - sphereRadius));

    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
        const TopoDS_Face face = TopoDS::Face(explorer.Current());
        const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
        double u1, u2, v1, v2;
        BRepTools::UVBounds(face, u1, u2, v1, v2);
        for (int i = 0; i <= 4; ++i) {
            for (int j = 1; j <= 4; ++j) {
                const double u = u1 + (u2 - u1) * i / 4.0;
                const double v = v1 + (v2 - v1) * j / 4.0;
                const gp_Pnt point = surface->Value(u, v);
                EXPECT_NEAR(point.Distance(sphereCenter), sphereRadius, 10.0 * TOL);
            }
        }
    }
}

} // namespace

TEST(CTiglCalotteSurfaceBuilder, CircularCap)
{
    const TopoDS_Wire wire = CircleWire();
    constexpr double depth = 0.25;
    const TopoDS_Shape shape = tigl::CTiglCalotteSurfaceBuilder(wire, FramePlane(), depth).Build();

    ExpectBoundaryAndDepth(wire, shape, depth);
    ExpectSphere(shape, GetFrameProperties(wire), depth);
}

TEST(CTiglCalotteSurfaceBuilder, Hemisphere)
{
    const TopoDS_Wire wire = CircleWire();
    constexpr double depth = 1.0;
    const TopoDS_Shape shape = tigl::CTiglCalotteSurfaceBuilder(wire, FramePlane(), depth).Build();

    ExpectBoundaryAndDepth(wire, shape, depth);
    ExpectSphere(shape, GetFrameProperties(wire), depth);
}

TEST(CTiglCalotteSurfaceBuilder, MajorCircularCap)
{
    const TopoDS_Wire wire = CircleWire();
    constexpr double depth = 2.0;
    const TopoDS_Shape shape = tigl::CTiglCalotteSurfaceBuilder(wire, FramePlane(), depth).Build();

    ExpectBoundaryAndDepth(wire, shape, depth);
    ExpectSphere(shape, GetFrameProperties(wire), depth);
}

TEST(CTiglCalotteSurfaceBuilder, TrimmedAndReversedEdges)
{
    const TopoDS_Wire wire = CircleWire(1.0, true);
    const TopoDS_Wire reversed = TopoDS::Wire(wire.Reversed());
    constexpr double depth = 0.4;

    const TopoDS_Shape shape = tigl::CTiglCalotteSurfaceBuilder(reversed, FramePlane(), depth).Build();
    ExpectBoundaryAndDepth(reversed, shape, depth);
    ExpectSphere(shape, GetFrameProperties(reversed), depth);
}

TEST(CTiglCalotteSurfaceBuilder, EllipticalCap)
{
    TopoDS_Wire wire = CircleWire();
    tigl::CTiglTransformation scaling;
    scaling.AddScaling(1.0, 2.0, 0.5);
    wire = TopoDS::Wire(scaling.Transform(wire));

    constexpr double depth = 0.3;
    const TopoDS_Shape shape = tigl::CTiglCalotteSurfaceBuilder(wire, FramePlane(), depth).Build();
    ExpectBoundaryAndDepth(wire, shape, depth);
}

TEST(CTiglCalotteSurfaceBuilder, GeneralizedSuperellipses)
{
    const std::vector<std::vector<double>> parameters = {
        {0.25, 5.0, 0.5, 3.0, 2.0},
        {0.5, 1.0, 1.0, 1.0, 1.0},
        {0.25, 0.5, 5.0, 0.5, 0.5}
    };

    for (const auto& p : parameters) {
        const TopoDS_Wire wire = BuildWireSuperEllipse(p[0], p[1], p[2], p[3], p[4], 1.e-7);
        constexpr double depth = 0.2;
        const TopoDS_Shape shape = tigl::CTiglCalotteSurfaceBuilder(wire, FramePlane(), depth, 1.e-6).Build();
        ExpectBoundaryAndDepth(wire, shape, depth);
    }
}

TEST(CTiglCalotteSurfaceBuilder, RejectsInvalidInput)
{
    const TopoDS_Wire circle = CircleWire();
    EXPECT_THROW(tigl::CTiglCalotteSurfaceBuilder(circle, FramePlane(), 0.0).Build(), tigl::CTiglError);
    EXPECT_THROW(tigl::CTiglCalotteSurfaceBuilder(circle, FramePlane(), -1.0).Build(), tigl::CTiglError);

    const TopoDS_Edge openEdge = BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, -1.0, 0.0), gp_Pnt(0.0, 1.0, 0.0)).Edge();
    const TopoDS_Wire openWire = BRepBuilderAPI_MakeWire(openEdge).Wire();
    EXPECT_THROW(tigl::CTiglCalotteSurfaceBuilder(openWire, FramePlane(), 0.2).Build(), tigl::CTiglError);

    BRepBuilderAPI_MakeWire nonPlanarMaker;
    nonPlanarMaker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(0.0, 1.0, 0.0)).Edge());
    nonPlanarMaker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, 1.0, 0.0), gp_Pnt(1.0, 0.0, 1.0)).Edge());
    nonPlanarMaker.Add(BRepBuilderAPI_MakeEdge(gp_Pnt(1.0, 0.0, 1.0), gp_Pnt(0.0, 0.0, 0.0)).Edge());
    EXPECT_THROW(tigl::CTiglCalotteSurfaceBuilder(nonPlanarMaker.Wire(), FramePlane(), 0.2).Build(), tigl::CTiglError);
}
