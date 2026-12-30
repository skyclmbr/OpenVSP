//
// This file is released under the terms of the NASA Open Source Agreement (NOSA)
// version 1.3 as detailed in the LICENSE file which accompanies this software.
//

// StructAssemblyScreen.h:
// Rob McDonald
//////////////////////////////////////////////////////////////////////

#if !defined(VSP_STRUCTASSEMBLYSCREEN_H_INCLUDED_)
#define VSP_STRUCTASSEMBLYSCREEN_H_INCLUDED_

#include "ScreenBase.h"
#include "GuiDevice.h"
#include "Vehicle.h"
#include "ScreenMgr.h"
#include "FeaStructure.h"
#include "ProcessUtil.h"
#include "MainVSPScreen.h"
#include "MainGLWindow.h"

using namespace std;

class StructAssemblyScreen;

typedef std::pair< StructAssemblyScreen*, vector<string> > batchmeshpair;

class StructAssemblyScreen : public TabScreen
{
public:
    StructAssemblyScreen( ScreenMgr* mgr );
    virtual ~StructAssemblyScreen();

    virtual void Show();
    virtual void LaunchBatchFEAMesh( const vector < string > &idvec );

    virtual void GuiDeviceCallBack( GuiDevice* device );

    virtual void CallBack( Fl_Widget* w );
    virtual void CloseCallBack( Fl_Widget *w );

    static void staticScreenCB( Fl_Widget *w, void* data )
    {
        ( ( StructAssemblyScreen* )data )->CallBack( w );
    }

    virtual void AddOutputText( const string &text );

    virtual bool Update();
    virtual void UpdateAssemblyTab();
    virtual void UpdateStructTab();
    virtual void UpdateConnectionTab();
    virtual void UpdateLoadAttachTab();
    virtual void UpdateDrawPartBrowser();

    virtual void LoadDrawObjs( vector< DrawObj* > &draw_obj_vec, bool always = false );
    virtual void MarkDOChanged();
    virtual bool GetVisBndBox( BndBox &bbox );

    ProcessUtil* getFeaMeshProcess()
    {
        return &m_FeaMeshProcess;
    }

private:

    GroupLayout m_ConsoleLayout;
    GroupLayout m_BorderConsoleLayout;
    GroupLayout m_AssemblyTabLayout;
    GroupLayout m_StructureTabLayout;
    GroupLayout m_ConnectionsScrollLayout;
    GroupLayout m_ConnectionsTabLayout;
    GroupLayout m_LoadsScrollLayout;
    GroupLayout m_LoadsTabLayout;
    GroupLayout m_FemTabLayout;

    //===== Console Items =====//
    Fl_Terminal* m_ConsoleDisplay;

    ProcessUtil m_FeaMeshProcess;

    //===== Common buttons =====//
    TriggerButton m_FeaReMeshAllButton;
    TriggerButton m_FeaMeshUnmeshedButton;
    TriggerButton m_FeaExportMeshButton;


    //===== Assembly Tab Items =====//
    TriggerButton m_AddAssemblyButton;
    TriggerButton m_DelAssemblyButton;

    ColResizeBrowser* m_AssemblySelectBrowser;
    vector < int > m_AssemblySelVec;
    vector < string > m_AssemblyIDs;

    StringInput m_AssemblyNameInput;

    //===== Structure Tab Items =====//
    ColResizeBrowser* m_StructureSelectBrowser;
    int m_StructureBrowserIndex;
    vector < int > m_StructureSelVec;

    Choice m_FeaStructureChoice;
    int m_StructureChoiceIndex;
    vector < string > m_StructIDs;

    TriggerButton m_AddFeaStructureButton;
    TriggerButton m_DelFeaStructureButton;
    TriggerButton m_AddAllFeaStructureButton;

    //===== Connection Items =====//
    ColResizeBrowser* m_ConnectionSelectBrowser;
    int m_ConnectionBrowserIndex;

    Choice m_ConnectionStartChoice;
    Choice m_ConnectionEndChoice;
    int m_ConnectionStartIndex;
    int m_ConnectionEndIndex;
    Choice m_ConnectionStartSurfIndxChoice;
    Choice m_ConnectionEndSurfIndxChoice;
    int m_ConnectionStartSurfIndex;
    int m_ConnectionEndSurfIndex;

    vector < string > m_FixPtIDs;
    vector < string > m_FixPtStructIDs;

    TriggerButton m_AddConnectionButton;
    TriggerButton m_DelConnectionButton;

    Choice m_ConnTypeChoice;
    Choice m_SpiderModeChoice;
    SliderAdjRangeInput m_SpiderRingsSlider;
    SliderAdjRangeInput m_SpiderRadiusSlider;
    Choice m_BushPropChoice;
    vector < string > m_BushPropIDs;
    Choice m_BushOrientChoice;
    Input m_BushOrientXInput;
    Input m_BushOrientYInput;
    Input m_BushOrientZInput;
    Choice m_ManualElemChoice;
    ColResizeBrowser* m_ManualPtBrowser;
    int m_ManualPtIndex;
    TriggerButton m_AddManualPtButton;
    TriggerButton m_DelManualPtButton;

    Choice m_FeaConnModeChoice;

    CheckButtonBit m_TxButton;
    CheckButtonBit m_TyButton;
    CheckButtonBit m_TzButton;
    CheckButtonBit m_RxButton;
    CheckButtonBit m_RyButton;
    CheckButtonBit m_RzButton;

    //===== Load Attachment Items =====//
    FeaLoadAttach* GetCurrLoadAttach();

    ColResizeBrowser* m_LoadAttachBrowser;
    int m_LoadAttachIndex;
    TriggerButton m_AddLoadAttachButton;
    TriggerButton m_DelLoadAttachButton;
    StringInput m_LoadAttachNameInput;

    StringInput m_LoadNameFilterInput;
    ColResizeBrowser* m_LoadPtBrowser;
    int m_LoadPtIndex;
    Choice m_LoadPtChoice;
    Choice m_LoadPtSurfIndxChoice;
    int m_LoadPtChoiceIndex;
    int m_LoadPtSurfIndex;
    TriggerButton m_AddLoadPtButton;
    TriggerButton m_DelLoadPtButton;

    ToggleButton m_LoadGenToggle;
    GeomPicker m_LoadGenGeomPicker;
    StringInput m_LoadGenPrefixInput;
    ToggleButton m_LoadGenSplitToggle;
    SliderAdjRangeInput m_LoadGenChordSlider;

    Fl_Check_Browser* m_LoadPropBrowser;
    vector < string > m_LoadPropIDs;

    Choice m_LoadRegionChoice;
    SliderAdjRangeInput m_LoadTolSlider;
    Input m_LoadVecXInput;
    Input m_LoadVecYInput;
    Input m_LoadVecZInput;
    ToggleButton m_LoadAutoTolToggle;
    SliderAdjRangeInput m_LoadAutoTolFactorSlider;
    SliderAdjRangeInput m_LoadMinTolSlider;
    SliderAdjRangeInput m_LoadMaxNodesSlider;
    ToggleButton m_LoadSkipFixPtToggle;
    Choice m_LoadRefCChoice;

    Fl_Browser* m_LoadResultBrowser;
    int m_ConnDrawBuildCnt;
    string m_LoadAttachParmKey;

    //===== FEM Items =====//
    ToggleButton m_StlFile;
    ToggleButton m_GmshFile;
    ToggleButton m_MassFile;
    ToggleButton m_NastFile;
    ToggleButton m_NkeyFile;
    ToggleButton m_CalcFile;

    TriggerButton m_SelectStlFile;
    TriggerButton m_SelectGmshFile;
    TriggerButton m_SelectMassFile;
    TriggerButton m_SelectNastFile;
    TriggerButton m_SelectNkeyFile;
    TriggerButton m_SelectCalcFile;

    StringOutput m_StlOutput;
    StringOutput m_GmshOutput;
    StringOutput m_MassOutput;
    StringOutput m_NastOutput;
    StringOutput m_NkeyOutput;
    StringOutput m_CalcOutput;

    ToggleButton m_DrawAsMeshButton;

    ToggleButton m_DrawMeshButton;
    ToggleButton m_ColorElementsButton;

    ToggleButton m_ColorByTag;
    ToggleButton m_ColorByReason;
    ToggleRadioGroup m_ColorByToggleGroup;

    ToggleButton m_DrawNodesToggle;
    ToggleButton m_DrawBCNodesToggle;
    ToggleButton m_DrawElementOrientVecToggle;
    ToggleButton m_DrawConnElemToggle;

    Fl_Check_Browser* m_DrawPartSelectBrowser;

    TriggerButton m_DrawAllButton;
    TriggerButton m_HideAllButton;

    //==== Private Variables ====//

    vector < string > m_BatchIDs;

    vector < string > m_DrawBrowserMeshIDVec;
    vector < int > m_DrawBrowserIndexVec;

};

#endif
