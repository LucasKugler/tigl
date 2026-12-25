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

#ifndef TIGLCREATORREFERENCEIMAGEOWNER_H
#define TIGLCREATORREFERENCEIMAGEOWNER_H

#include <AIS_InteractiveContext.hxx>
#include <AIS_InteractiveObject.hxx>
#include <AIS_ListIteratorOfListOfInteractive.hxx>
#include <Graphic3d_DisplayPriority.hxx>
#include <Standard_Transient.hxx>
#include <Standard_Type.hxx>

#include <vector>

/** Marks AIS objects which are visual aids, never model geometry. */
class ReferenceImageOwner : public Standard_Transient
{
public:
    DEFINE_STANDARD_RTTIEXT(ReferenceImageOwner, Standard_Transient)
};

DEFINE_STANDARD_HANDLE(ReferenceImageOwner, Standard_Transient)

inline bool isReferenceImageObject(const Handle(AIS_InteractiveObject)& object)
{
    return !object.IsNull() && object->HasOwner() &&
           object->GetOwner()->IsKind(STANDARD_TYPE(ReferenceImageOwner));
}

/** Suspends reference presentations while OCCT applies its global display-mode semantics. */
class ReferenceImageDisplayModeSuspension
{
public:
    explicit ReferenceImageDisplayModeSuspension(const Handle(AIS_InteractiveContext)& context,
                                                 Standard_Boolean updateViewer = Standard_False)
        : myContext(context), myUpdateViewer(updateViewer)
    {
        if (myContext.IsNull()) {
            return;
        }
        AIS_ListOfInteractive objects;
        myContext->ObjectsInside(objects);
        AIS_ListIteratorOfListOfInteractive iterator;
        for (iterator.Initialize(objects); iterator.More(); iterator.Next()) {
            const Handle(AIS_InteractiveObject)& object = iterator.Value();
            if (!isReferenceImageObject(object)) {
                continue;
            }
            State state;
            state.object = object;
            state.status = myContext->DisplayStatus(object);
            state.selected = myContext->IsSelected(object);
            state.hasDisplayMode = object->HasDisplayMode();
            state.displayMode = object->DisplayMode();
            state.effectiveMode = state.hasDisplayMode ? state.displayMode : myContext->DisplayMode();
            state.hasPresentation = object->HasPresentation();
            state.priority = state.hasPresentation ? myContext->DisplayPriority(object)
                                                   : Graphic3d_DisplayPriority_Normal;
            myStates.push_back(state);
            myContext->Remove(object, Standard_False);
        }
    }

    ~ReferenceImageDisplayModeSuspension()
    {
        if (myContext.IsNull()) {
            return;
        }
        for (const State& state : myStates) {
            if (state.status == PrsMgr_DisplayStatus_None) {
                myContext->Load(state.object, -1);
            }
            else {
                myContext->Display(state.object, state.effectiveMode, -1, Standard_False,
                                   PrsMgr_DisplayStatus_Displayed);
                if (state.status == PrsMgr_DisplayStatus_Erased) {
                    myContext->Erase(state.object, Standard_False);
                }
            }
            if (state.hasDisplayMode) {
                state.object->SetDisplayMode(state.displayMode);
            }
            else {
                state.object->UnsetDisplayMode();
            }
            if (state.hasPresentation) {
                myContext->SetDisplayPriority(state.object, state.priority);
            }
            if (myContext->IsSelected(state.object) != state.selected) {
                myContext->AddOrRemoveSelected(state.object, Standard_False);
            }
        }
        if (myUpdateViewer) {
            myContext->UpdateCurrentViewer();
        }
    }

private:
    struct State
    {
        Handle(AIS_InteractiveObject) object;
        PrsMgr_DisplayStatus status{PrsMgr_DisplayStatus_None};
        bool selected{false};
        bool hasDisplayMode{false};
        Standard_Integer displayMode{-1};
        Standard_Integer effectiveMode{0};
        bool hasPresentation{false};
        Graphic3d_DisplayPriority priority{Graphic3d_DisplayPriority_Normal};
    };

    Handle(AIS_InteractiveContext) myContext;
    Standard_Boolean myUpdateViewer;
    std::vector<State> myStates;
};

/** Applies OCCT's original global display-mode operation without changing references. */
inline void setModelDisplayMode(const Handle(AIS_InteractiveContext)& context,
                                Standard_Integer mode,
                                Standard_Boolean updateViewer)
{
    if (context.IsNull()) {
        return;
    }
    ReferenceImageDisplayModeSuspension suspension(context, updateViewer);
    context->SetDisplayMode(mode, updateViewer);
}

#endif // TIGLCREATORREFERENCEIMAGEOWNER_H
