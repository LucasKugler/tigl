/*
* Copyright (C) 2018 German Aerospace Center (DLR/SC)
*
* Created: 2018-11-16 Jan Kleinert <jan.kleinert@dlr.de>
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

#include "CTiglEngineNacelleBuilder.h"
#include "CNamedShape.h"
#include "CTiglError.h"
#include <TopoDS_Compound.hxx>
#include <TopoDS_Builder.hxx>
#include <BRepBuilderAPI_Transform.hxx>

namespace tigl {

CTiglEngineNacelleBuilder::CTiglEngineNacelleBuilder(const CCPACSEngineNacelle& nacelle)
{
    Init(nacelle, nullptr, nacelle.GetUID());
}

CTiglEngineNacelleBuilder::CTiglEngineNacelleBuilder(const CCPACSEngineNacelle& nacelle, const CTiglTransformation& transformation)
{
    Init(nacelle, &transformation, nacelle.GetUID());
}

CTiglEngineNacelleBuilder::CTiglEngineNacelleBuilder(const CCPACSEngineNacelle& nacelle, const std::string& shapeName)
{
    Init(nacelle, nullptr, shapeName);
}

CTiglEngineNacelleBuilder::CTiglEngineNacelleBuilder(const CCPACSEnginePolarNacelleGeometry& nacelle)
{
    Init(nacelle, nullptr, "polarNacelle");
}

CTiglEngineNacelleBuilder::CTiglEngineNacelleBuilder(const CCPACSEnginePolarNacelleGeometry& nacelle, const CTiglTransformation& transformation)
{
    Init(nacelle, &transformation, "polarNacelle");
}

CTiglEngineNacelleBuilder::CTiglEngineNacelleBuilder(const CCPACSEnginePolarNacelleGeometry& nacelle, const std::string& shapeName)
{
    Init(nacelle, nullptr, shapeName);
}

PNamedShape CTiglEngineNacelleBuilder::BuildShape()
{
    if (!m_fanCowl) {
        throw CTiglError("CTiglEngineNacelleBuilder: no fan cowl available", TIGL_ERROR);
    }

    std::vector<PNamedShape> shapes;
    shapes.push_back(m_fanCowl->BuildLoft());

    if (m_coreCowl) {
        shapes.push_back(m_coreCowl->BuildLoft());
    }

    if (m_centerCowl) {
        shapes.push_back(m_centerCowl->BuildLoft());
    }

    TopoDS_Compound compound;
    TopoDS_Builder builder;
    builder.MakeCompound(compound);
    for (const auto& shape : shapes) {
        if (m_transformation) {
            builder.Add(compound, m_transformation->Transform(shape->Shape()));
        }
        else {
            builder.Add(compound, shape->Shape());
        }
    }

    return PNamedShape(new CNamedShape(compound, m_shapeName));
}

CTiglEngineNacelleBuilder::operator PNamedShape()
{
    return BuildShape();
}

} //namespace tigl
