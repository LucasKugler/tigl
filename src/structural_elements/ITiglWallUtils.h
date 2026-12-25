// ITiglWallUtils.h

#pragma once

#include "CCPACSFuselage.h"
#include "CCPACSFuselageStructure.h"
#include "CCPACSVessel.h"
#include "CCPACSVesselStructure.h"
#include "CCPACSWalls.h"
#include "CTiglError.h"
#include "tigl_internal.h"

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt.hxx>

#include <vector>

namespace tigl
{

// Computes all distinct intersection points of a line with the complete shape.
// Hits are sorted along the line and hits on shared face seams are collapsed
// geometrically within the given tolerance.
TIGL_EXPORT std::vector<gp_Pnt> GetLineShapeIntersections(const TopoDS_Shape& shape,
                                                          const gp_Lin& line,
                                                          double firstParameter,
                                                          double lastParameter,
                                                          double tolerance = 1.e-5);

// Like GetLineShapeIntersections, but throws if there is not exactly one
// distinct intersection point.
TIGL_EXPORT gp_Pnt GetUniqueLineShapeIntersection(const TopoDS_Shape& shape,
                                                  const gp_Lin& line,
                                                  double firstParameter,
                                                  double lastParameter,
                                                  double tolerance = 1.e-5);

// Selects the connected retained face region from the panel fragments returned by
// the splitter. A shared edge can connect faces; a vertex-only contact cannot.
// Throws if no retained region or multiple disconnected retained regions contain
// the point.
TIGL_EXPORT std::vector<TopoDS_Face> SelectRetainedFlushFaces(const TopoDS_Shape& splitResult,
                                                              const gp_Pnt& adjacentBasePoint,
                                                              const TopoDS_Shape* referencedShape = nullptr);

template <typename T> const CCPACSWalls& GetWalls(const T* wallObject)
{
    const auto* wallSegments = wallObject->GetParent();
    if (!wallSegments) {
        throw CTiglError("Error in GetWalls. Null pointer returned.", TIGL_NULL_POINTER);
    }

    const auto* walls = wallSegments->GetParent();
    if (!walls) {
        throw CTiglError("Error in GetWalls. Null pointer returned.", TIGL_NULL_POINTER);
    }

    return *walls;
}

template <typename T> const CCPACSFuselage& GetFuselage(const T* wallObject)
{
    const CCPACSWalls& walls = GetWalls(wallObject);

    const auto* fuselageStructure = walls.GetParent<CCPACSFuselageStructure>();
    if (!fuselageStructure) {
        throw CTiglError("Cannot get fuselage structure in GetFuselage. Null pointer parent.", TIGL_NULL_POINTER);
    }

    const auto* fuselage = fuselageStructure->GetParent();
    if (!fuselage) {
        throw CTiglError("Cannot get fuselage in GetFuselage. Null pointer parent.", TIGL_NULL_POINTER);
    }

    return *fuselage;
}

template <typename T> const CCPACSVessel& GetVessel(const T* wallObject)
{
    const CCPACSWalls& walls = GetWalls(wallObject);

    const auto* vesselStructure = walls.GetParent<CCPACSVesselStructure>();
    if (!vesselStructure) {
        throw CTiglError("Cannot get vessel structure in GetVessel. Null pointer parent.", TIGL_NULL_POINTER);
    }

    const auto* vessel = vesselStructure->GetParent();
    if (!vessel) {
        throw CTiglError("Cannot get vessel in GetVessel. Null pointer parent.", TIGL_NULL_POINTER);
    }

    return *vessel;
}

} // namespace tigl
