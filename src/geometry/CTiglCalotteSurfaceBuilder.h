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

#pragma once

#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pln.hxx>
#include <Precision.hxx>

#include "tigl_internal.h"

namespace tigl
{

/**
 * @brief Builds a curved membrane from a closed planar wire.
 *
 * The wire's area centroid and area-equivalent radius R=sqrt(A/pi) define a
 * reference circular cap. The actual wire is mapped radially onto that cap,
 * so a circular wire produces a spherical cap and a non-circular wire produces
 * a radially mapped cap. The maximum depth is measured along the plane normal.
 * Depths greater than R produce major caps whose intermediate sections can
 * expand beyond the original contour. Consumers requiring a unique axial
 * intersection must restrict the depth or define how to select an intersection.
 *
 * The result is a single open shell. Its outer boundary is the input wire and its
 * opposite boundary degenerates to the cap apex.
 */
class CTiglCalotteSurfaceBuilder
{
public:
    TIGL_EXPORT CTiglCalotteSurfaceBuilder(const TopoDS_Wire& wire,
                                           const gp_Pln& plane,
                                           double depth,
                                           double tolerance = Precision::Confusion());

    TIGL_EXPORT TopoDS_Shape Build() const;

private:
    TopoDS_Wire m_wire;
    gp_Pln m_plane;
    double m_depth;
    double m_tolerance;
};

} // namespace tigl
