//
// This file is released under the terms of the NASA Open Source Agreement (NOSA)
// version 1.3 as detailed in the LICENSE file which accompanies this software.
//

// StructAssemblyScreen.cpp: implementation of the StructAssemblyScreen class.
//
//////////////////////////////////////////////////////////////////////

#ifdef WIN32
#undef _HAS_STD_BYTE
#define _HAS_STD_BYTE 0
#endif

#include "StructAssemblyScreen.h"
#include "FeaMeshMgr.h"
#include "StructureMgr.h"
#include "ManageViewScreen.h"
#include "GraphicEngine.h"
#include "Display.h"
#include "Camera.h"
#include "ParmMgr.h"
#include "StlHelper.h"

using namespace vsp;

//////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// Construction/Destruction
//////////////////////////////////////////////////////////////////////

#define ASSEMBLY_CONSOLE_HEIGHT 226

StructAssemblyScreen::StructAssemblyScreen( ScreenMgr* mgr ) : TabScreen( mgr, 550, 494 + ASSEMBLY_CONSOLE_HEIGHT, "FEA Assembly", "", ASSEMBLY_CONSOLE_HEIGHT )
{
    m_FLTK_Window->callback( staticCloseCB, this );

    int border = 5;

    Fl_Group* assyTab = AddTab( "Assembly" );
    Fl_Group* assyTabGroup = AddSubGroup( assyTab, border );
    Fl_Group* structTab = AddTab( "Structures" );
    Fl_Group* structTabGroup = AddSubGroup( structTab, border );
    Fl_Group* conTab = AddTab( "Connections" );
    Fl_Group* conTabGroup = AddSubScroll( conTab, border );
    Fl_Group* loadTab = AddTab( "Load Attachments" );
    Fl_Group* loadTabGroup = AddSubScroll( loadTab, border );
    Fl_Group* femTab = AddTab( "FEM" );
    Fl_Group* femTabGroup = AddSubGroup( femTab, border );

    //=== Create Console Area ===//
    m_ConsoleLayout.SetGroupAndScreen( m_FLTK_Window, this );

    m_ConsoleLayout.AddY( m_ConsoleLayout.GetRemainY() - ASSEMBLY_CONSOLE_HEIGHT );

    m_ConsoleLayout.AddYGap();
    m_ConsoleLayout.AddX( border );

    m_ConsoleLayout.AddSubGroupLayout( m_BorderConsoleLayout, m_ConsoleLayout.GetRemainX() - border,
                                       m_ConsoleLayout.GetRemainY() - border );

    m_ConsoleDisplay = m_BorderConsoleLayout.AddFlTerminal(  m_BorderConsoleLayout.GetRemainY()
                                                               - 3 * m_BorderConsoleLayout.GetStdHeight()
                                                               - m_BorderConsoleLayout.GetGapHeight()  );
    m_ConsoleDisplay->display_columns( 300 );
    m_ConsoleDisplay->history_lines( 1000 );

    m_FLTK_Window->resizable( m_ConsoleLayout.GetGroup() );
    m_ConsoleLayout.GetGroup()->resizable( m_BorderConsoleLayout.GetGroup() );
    m_BorderConsoleLayout.GetGroup()->resizable( m_ConsoleDisplay );

    m_BorderConsoleLayout.AddYGap();

    m_BorderConsoleLayout.AddButton( m_DrawAsMeshButton, "Draw as Mesh When Ready" );

    m_BorderConsoleLayout.SetSameLineFlag( true );
    m_BorderConsoleLayout.SetFitWidthFlag( false );

    m_BorderConsoleLayout.SetButtonWidth( m_BorderConsoleLayout.GetW() / 2 );


    m_BorderConsoleLayout.AddButton( m_FeaReMeshAllButton, "Re-Mesh All" );
    m_BorderConsoleLayout.AddButton( m_FeaMeshUnmeshedButton, "Mesh Unmeshed" );
    m_BorderConsoleLayout.ForceNewLine();

    m_BorderConsoleLayout.SetButtonWidth( m_BorderConsoleLayout.GetW() );

    m_BorderConsoleLayout.AddButton( m_FeaExportMeshButton, "Export FEM" );

    //=== Assembly Tab ===//
    assyTab->show();

    m_AssemblyTabLayout.SetGroupAndScreen( assyTabGroup, this );

    m_AssemblyTabLayout.AddDividerBox( "Assembly Selection" );

    // Pointer for the widths of each column in the browser to support resizing
    // Last column width must be 0
    static int assy_col_widths[] = { 400, 0 }; // widths for each column

    int browser_h = 120;
    m_AssemblySelectBrowser = m_AssemblyTabLayout.AddColResizeBrowser( assy_col_widths, 1, browser_h );
    m_AssemblySelectBrowser->Init( this, m_AssemblyTabLayout.GetGroup() );
    m_AssemblySelectBrowser->type( FL_MULTI_BROWSER );

    int buttonwidth = m_AssemblyTabLayout.GetButtonWidth();

    m_AssemblyTabLayout.SetChoiceButtonWidth( buttonwidth );
    m_AssemblyTabLayout.SetSliderWidth( ( m_AssemblyTabLayout.GetW() - ( 2 * m_AssemblyTabLayout.GetButtonWidth() ) ) / 2 );

    m_AssemblyTabLayout.SetSameLineFlag( true );
    m_AssemblyTabLayout.SetFitWidthFlag( false );

    m_AssemblyTabLayout.SetButtonWidth( m_AssemblyTabLayout.GetRemainX() / 2 );

    m_AssemblyTabLayout.AddButton( m_AddAssemblyButton, "Add Assembly" );
    m_AssemblyTabLayout.AddButton( m_DelAssemblyButton, "Delete Assembly" );

    m_AssemblyTabLayout.ForceNewLine();
    m_AssemblyTabLayout.AddYGap();

    m_AssemblyTabLayout.SetSameLineFlag( false );
    m_AssemblyTabLayout.SetFitWidthFlag( true );

    m_AssemblyTabLayout.AddInput( m_AssemblyNameInput, "Assembly Name" );


    //=== Structure Tab ===//

    m_StructureTabLayout.SetGroupAndScreen( structTabGroup, this );

    m_StructureTabLayout.AddDividerBox( "Structure Selection" );

    static int struct_col_widths[] = { 300, 100, 0 }; // widths for each column

    m_StructureSelectBrowser = m_StructureTabLayout.AddColResizeBrowser( struct_col_widths, 2, browser_h );
    m_StructureSelectBrowser->callback( staticScreenCB, this );
    m_StructureSelectBrowser->type( FL_MULTI_BROWSER );

    m_StructureTabLayout.AddChoice( m_FeaStructureChoice, "Structure" );

    m_StructureTabLayout.SetSameLineFlag( false );
    m_StructureTabLayout.SetFitWidthFlag( true );

    m_StructureTabLayout.AddButton( m_AddFeaStructureButton, "Add Structure" );
    m_StructureTabLayout.AddButton( m_AddAllFeaStructureButton, "Add All Structures" );
    m_StructureTabLayout.AddButton( m_DelFeaStructureButton, "Delete Structure" );

    //=== Connection Tab ===//

    // The tab scrolls.  Its contents stop short of the scroll bar.
    m_ConnectionsScrollLayout.SetGroupAndScreen( conTabGroup, this );
    m_ConnectionsScrollLayout.AddSubGroupLayout( m_ConnectionsTabLayout, m_ConnectionsScrollLayout.GetW() - Fl::scrollbar_size() - 2, 1000 );

    m_ConnectionsTabLayout.AddDividerBox( "Connection Selection" );

    static int con_col_widths[] = { 100, 75, 25, 100, 75, 25, 0 }; // widths for each column

    m_ConnectionSelectBrowser = m_ConnectionsTabLayout.AddColResizeBrowser( con_col_widths, 6, 100 );
    m_ConnectionSelectBrowser->callback( staticScreenCB, this );

    m_ConnectionsTabLayout.SetSameLineFlag( true );
    m_ConnectionsTabLayout.SetFitWidthFlag( false );

    m_ConnectionsTabLayout.SetChoiceButtonWidth( m_ConnectionsTabLayout.GetRemainX() / 4 );
    m_ConnectionsTabLayout.SetSliderWidth( m_ConnectionsTabLayout.GetRemainX() / 4 );

    m_ConnectionsTabLayout.AddChoice( m_ConnectionStartChoice, "Ref Point" );
    m_ConnectionsTabLayout.AddChoice( m_ConnectionStartSurfIndxChoice, "Index" );

    m_ConnectionsTabLayout.ForceNewLine();

    m_ConnectionsTabLayout.AddChoice( m_ConnectionEndChoice, "Connected Point" );
    m_ConnectionsTabLayout.AddChoice( m_ConnectionEndSurfIndxChoice, "Index" );

    m_ConnectionsTabLayout.ForceNewLine();

    m_ConnectionsTabLayout.SetButtonWidth( m_ConnectionsTabLayout.GetRemainX() / 2 );

    m_ConnectionsTabLayout.AddButton( m_AddConnectionButton, "Add Connection" );
    m_ConnectionsTabLayout.AddButton( m_DelConnectionButton, "Delete Connection" );
    m_ConnectionsTabLayout.ForceNewLine();

    m_ConnectionsTabLayout.SetSameLineFlag( false );
    m_ConnectionsTabLayout.SetFitWidthFlag( true );

    m_ConnectionsTabLayout.AddDividerBox( "Connection Definition" );

    m_ConnectionsTabLayout.SetChoiceButtonWidth( m_ConnectionsTabLayout.GetW() / 4 );
    m_ConnectionsTabLayout.SetSliderWidth( m_ConnectionsTabLayout.GetW() / 4 );

    m_ConnectionsTabLayout.AddChoice( m_ConnTypeChoice, "Type" );
    m_ConnTypeChoice.AddItem( "RBE2 (original)", vsp::FEA_CONN_RBE2 );
    m_ConnTypeChoice.AddItem( "RBE3-CBUSH-RBE3", vsp::FEA_CONN_RBE3_CBUSH_RBE3 );
    m_ConnTypeChoice.AddItem( "RBE3", vsp::FEA_CONN_RBE3 );
    m_ConnTypeChoice.AddItem( "CBUSH", vsp::FEA_CONN_CBUSH );
    m_ConnTypeChoice.AddItem( "Manual (one Ref Point to many)", vsp::FEA_CONN_MANUAL );
    m_ConnTypeChoice.UpdateItems();

    m_ConnectionsTabLayout.AddChoice( m_SpiderModeChoice, "Spider" );
    m_SpiderModeChoice.AddItem( "None", vsp::FEA_SPIDER_NONE );
    m_SpiderModeChoice.AddItem( "Rings of Elements", vsp::FEA_SPIDER_RINGS );
    m_SpiderModeChoice.AddItem( "Radius", vsp::FEA_SPIDER_RADIUS );
    m_SpiderModeChoice.UpdateItems();

    m_ConnectionsTabLayout.SetButtonWidth( m_ConnectionsTabLayout.GetW() / 4 );
    m_ConnectionsTabLayout.AddSlider( m_SpiderRingsSlider, "Rings", 10, "%5.0f" );
    m_ConnectionsTabLayout.AddSlider( m_SpiderRadiusSlider, "Radius", 1, "%7.4g" );

    m_ConnectionsTabLayout.AddChoice( m_BushPropChoice, "Bush Property" );

    m_ConnectionsTabLayout.SetSameLineFlag( true );
    m_ConnectionsTabLayout.SetFitWidthFlag( false );

    int orient_w = m_ConnectionsTabLayout.GetW() / 2;
    m_ConnectionsTabLayout.SetChoiceButtonWidth( m_ConnectionsTabLayout.GetW() / 4 );
    m_ConnectionsTabLayout.AddChoice( m_BushOrientChoice, "Bush Axes", orient_w );
    m_BushOrientChoice.AddItem( "Auto", vsp::FEA_BUSH_ORIENT_AUTO );
    m_BushOrientChoice.AddItem( "Global", vsp::FEA_BUSH_ORIENT_GLOBAL );
    m_BushOrientChoice.AddItem( "Vector", vsp::FEA_BUSH_ORIENT_VECTOR );
    m_BushOrientChoice.UpdateItems();

    m_ConnectionsTabLayout.SetButtonWidth( 15 );
    m_ConnectionsTabLayout.SetInputWidth( ( m_ConnectionsTabLayout.GetW() - orient_w ) / 3 - 15 );
    m_ConnectionsTabLayout.AddInput( m_BushOrientXInput, "X", "%6.3f", 0, 1.0 );
    m_ConnectionsTabLayout.AddInput( m_BushOrientYInput, "Y", "%6.3f", 0, 1.0 );
    m_ConnectionsTabLayout.AddInput( m_BushOrientZInput, "Z", "%6.3f", 0, 1.0 );
    m_ConnectionsTabLayout.ForceNewLine();

    m_ConnectionsTabLayout.SetSameLineFlag( false );
    m_ConnectionsTabLayout.SetFitWidthFlag( true );

    m_ConnectionsTabLayout.AddChoice( m_ManualElemChoice, "Manual Element" );
    m_ManualElemChoice.AddItem( "RBE3", vsp::FEA_MANUAL_RBE3 );
    m_ManualElemChoice.AddItem( "RBE2", vsp::FEA_MANUAL_RBE2 );
    m_ManualElemChoice.UpdateItems();

    static int manual_col_widths[] = { 230, 200, 50, 0 }; // widths for each column
    m_ManualPtBrowser = m_ConnectionsTabLayout.AddColResizeBrowser( manual_col_widths, 3, 70 );
    m_ManualPtBrowser->callback( staticScreenCB, this );

    m_ConnectionsTabLayout.SetSameLineFlag( true );
    m_ConnectionsTabLayout.SetFitWidthFlag( false );
    m_ConnectionsTabLayout.SetButtonWidth( m_ConnectionsTabLayout.GetW() / 2 );
    m_ConnectionsTabLayout.AddButton( m_AddManualPtButton, "Add Connected Point" );
    m_ConnectionsTabLayout.AddButton( m_DelManualPtButton, "Remove Connected Point" );
    m_ConnectionsTabLayout.ForceNewLine();

    m_ConnectionsTabLayout.SetSameLineFlag( false );
    m_ConnectionsTabLayout.SetFitWidthFlag( true );

    m_ConnectionsTabLayout.AddDividerBox( "Connected Degrees of Freedom" );

    m_ConnectionsTabLayout.AddChoice( m_FeaConnModeChoice, "Mode" );
    m_FeaConnModeChoice.AddItem( "User", vsp::FEA_BCM_USER );
    m_FeaConnModeChoice.AddItem( "All", vsp::FEA_BCM_ALL );
    m_FeaConnModeChoice.AddItem( "Pin", vsp::FEA_BCM_PIN );
    m_FeaConnModeChoice.UpdateItems();

    m_ConnectionsTabLayout.SetSameLineFlag( true );
    m_ConnectionsTabLayout.SetFitWidthFlag( false );

    m_ConnectionsTabLayout.SetButtonWidth( m_ConnectionsTabLayout.GetW() / 4 );

    m_ConnectionsTabLayout.AddLabel( "Translation:", m_ConnectionsTabLayout.GetButtonWidth() );

    m_ConnectionsTabLayout.AddButton( m_TxButton, "X", 1 << 0 );
    m_ConnectionsTabLayout.AddButton( m_TyButton, "Y", 1 << 1 );
    m_ConnectionsTabLayout.AddButton( m_TzButton, "Z", 1 << 2 );

    m_ConnectionsTabLayout.ForceNewLine();

    m_ConnectionsTabLayout.AddLabel( "Rotation:", m_ConnectionsTabLayout.GetButtonWidth() );
    m_ConnectionsTabLayout.AddButton( m_RxButton, "X", 1 << 3 );
    m_ConnectionsTabLayout.AddButton( m_RyButton, "Y", 1 << 4 );
    m_ConnectionsTabLayout.AddButton( m_RzButton, "Z", 1 << 5 );
    m_ConnectionsTabLayout.ForceNewLine();

    m_ConnectionsTabLayout.GetGroup()->resizable( nullptr );
    m_ConnectionsTabLayout.GetGroup()->size( m_ConnectionsTabLayout.GetW(), m_ConnectionsTabLayout.GetY() - m_ConnectionsTabLayout.GetStartY() );

    //=== Load Attachments Tab ===//

    m_LoadsScrollLayout.SetGroupAndScreen( loadTabGroup, this );
    m_LoadsScrollLayout.AddSubGroupLayout( m_LoadsTabLayout, m_LoadsScrollLayout.GetW() - Fl::scrollbar_size() - 2, 1200 );

    m_LoadsTabLayout.AddDividerBox( "Load Attachment Rules" );

    static int la_col_widths[] = { 170, 70, 70, 150, 0 }; // widths for each column
    m_LoadAttachBrowser = m_LoadsTabLayout.AddColResizeBrowser( la_col_widths, 4, 80 );
    m_LoadAttachBrowser->callback( staticScreenCB, this );

    m_LoadsTabLayout.SetSameLineFlag( true );
    m_LoadsTabLayout.SetFitWidthFlag( false );
    m_LoadsTabLayout.SetButtonWidth( m_LoadsTabLayout.GetW() / 2 );
    m_LoadsTabLayout.AddButton( m_AddLoadAttachButton, "Add Rule" );
    m_LoadsTabLayout.AddButton( m_DelLoadAttachButton, "Delete Rule" );
    m_LoadsTabLayout.ForceNewLine();
    m_LoadsTabLayout.SetSameLineFlag( false );
    m_LoadsTabLayout.SetFitWidthFlag( true );

    m_LoadsTabLayout.SetButtonWidth( m_LoadsTabLayout.GetW() / 4 );
    m_LoadsTabLayout.SetChoiceButtonWidth( m_LoadsTabLayout.GetW() / 4 );
    m_LoadsTabLayout.SetSliderWidth( m_LoadsTabLayout.GetW() / 4 );

    m_LoadsTabLayout.AddInput( m_LoadAttachNameInput, "Name" );

    m_LoadsTabLayout.AddDividerBox( "Load Points" );

    m_LoadsTabLayout.AddInput( m_LoadNameFilterInput, "Name Filter" );

    static int lp_col_widths[] = { 230, 200, 50, 0 }; // widths for each column
    m_LoadPtBrowser = m_LoadsTabLayout.AddColResizeBrowser( lp_col_widths, 3, 70 );
    m_LoadPtBrowser->callback( staticScreenCB, this );

    m_LoadsTabLayout.SetSameLineFlag( true );
    m_LoadsTabLayout.SetFitWidthFlag( false );
    m_LoadsTabLayout.SetChoiceButtonWidth( m_LoadsTabLayout.GetW() / 4 );
    m_LoadsTabLayout.AddChoice( m_LoadPtChoice, "Fixed Point", 3 * m_LoadsTabLayout.GetW() / 4 );
    m_LoadsTabLayout.SetChoiceButtonWidth( m_LoadsTabLayout.GetW() / 8 );
    m_LoadsTabLayout.AddChoice( m_LoadPtSurfIndxChoice, "Index" );
    m_LoadsTabLayout.ForceNewLine();

    m_LoadsTabLayout.SetButtonWidth( m_LoadsTabLayout.GetW() / 2 );
    m_LoadsTabLayout.AddButton( m_AddLoadPtButton, "Add Load Point" );
    m_LoadsTabLayout.AddButton( m_DelLoadPtButton, "Remove Load Point" );
    m_LoadsTabLayout.ForceNewLine();
    m_LoadsTabLayout.SetSameLineFlag( false );
    m_LoadsTabLayout.SetFitWidthFlag( true );

    m_LoadsTabLayout.SetButtonWidth( m_LoadsTabLayout.GetW() / 4 );
    m_LoadsTabLayout.SetChoiceButtonWidth( m_LoadsTabLayout.GetW() / 4 );

    m_LoadsTabLayout.AddDividerBox( "Generated Load Points" );

    m_LoadsTabLayout.AddButton( m_LoadGenToggle, "Distribute Points Along U Spacing" );
    m_LoadGenGeomPicker.SetIncludeNone( true );
    m_LoadsTabLayout.AddGeomPicker( m_LoadGenGeomPicker, 0, "Geom" );
    m_LoadsTabLayout.AddInput( m_LoadGenPrefixInput, "Name Prefix" );
    m_LoadsTabLayout.AddButton( m_LoadGenSplitToggle, "Split Strips at Control Surfaces" );
    m_LoadsTabLayout.AddSlider( m_LoadGenChordSlider, "Chord Frac", 1, "%5.3f" );

    m_LoadsTabLayout.AddDividerBox( "Attached Properties (Shell and Beam)" );

    m_LoadPropBrowser = m_LoadsTabLayout.AddCheckBrowser( 70 );
    m_LoadPropBrowser->callback( staticScreenCB, this );
    m_LoadsTabLayout.AddY( 70 - m_LoadsTabLayout.GetStdHeight() );

    m_LoadsTabLayout.AddDividerBox( "Node Selection" );

    m_LoadsTabLayout.AddChoice( m_LoadRegionChoice, "Region" );
    m_LoadRegionChoice.AddItem( "Slab Along X", vsp::FEA_LOAD_SLAB_X );
    m_LoadRegionChoice.AddItem( "Slab Along Y", vsp::FEA_LOAD_SLAB_Y );
    m_LoadRegionChoice.AddItem( "Slab Along Z", vsp::FEA_LOAD_SLAB_Z );
    m_LoadRegionChoice.AddItem( "Slab Along Vector", vsp::FEA_LOAD_SLAB_VECTOR );
    m_LoadRegionChoice.AddItem( "Slab Along Parent U", vsp::FEA_LOAD_SLAB_PARENT_U );
    m_LoadRegionChoice.AddItem( "Slab Along Parent W", vsp::FEA_LOAD_SLAB_PARENT_W );
    m_LoadRegionChoice.AddItem( "Sphere", vsp::FEA_LOAD_SPHERE );
    m_LoadRegionChoice.UpdateItems();

    m_LoadsTabLayout.SetSameLineFlag( true );
    m_LoadsTabLayout.SetFitWidthFlag( false );
    int lvec_w = m_LoadsTabLayout.GetW() / 4;
    m_LoadsTabLayout.AddLabel( "Vector:", lvec_w );
    m_LoadsTabLayout.SetButtonWidth( 15 );
    m_LoadsTabLayout.SetInputWidth( ( m_LoadsTabLayout.GetW() - lvec_w ) / 3 - 15 );
    m_LoadsTabLayout.AddInput( m_LoadVecXInput, "X", "%6.3f", 0, 1.0 );
    m_LoadsTabLayout.AddInput( m_LoadVecYInput, "Y", "%6.3f", 0, 1.0 );
    m_LoadsTabLayout.AddInput( m_LoadVecZInput, "Z", "%6.3f", 0, 1.0 );
    m_LoadsTabLayout.ForceNewLine();
    m_LoadsTabLayout.SetSameLineFlag( false );
    m_LoadsTabLayout.SetFitWidthFlag( true );
    m_LoadsTabLayout.SetButtonWidth( m_LoadsTabLayout.GetW() / 4 );

    m_LoadsTabLayout.AddSlider( m_LoadTolSlider, "Tolerance", 1, "%7.4g" );
    m_LoadsTabLayout.AddButton( m_LoadAutoTolToggle, "Tolerance From U Spacing (Generated Points)" );
    m_LoadsTabLayout.AddSlider( m_LoadAutoTolFactorSlider, "Spacing Factor", 2, "%5.3f" );
    m_LoadsTabLayout.AddSlider( m_LoadMinTolSlider, "Min Tolerance", 1, "%7.4g" );
    m_LoadsTabLayout.AddSlider( m_LoadMaxNodesSlider, "Max Nodes", 50, "%5.0f" );
    m_LoadsTabLayout.AddButton( m_LoadSkipFixPtToggle, "Skip Nodes at Fixed Points" );

    m_LoadsTabLayout.AddChoice( m_LoadRefCChoice, "RBE3 REFC" );
    m_LoadRefCChoice.AddItem( "Auto", vsp::FEA_LOAD_REFC_AUTO );
    m_LoadRefCChoice.AddItem( "123", vsp::FEA_LOAD_REFC_123 );
    m_LoadRefCChoice.AddItem( "123456", vsp::FEA_LOAD_REFC_123456 );
    m_LoadRefCChoice.UpdateItems();

    m_LoadsTabLayout.AddDividerBox( "Result (After Meshing)" );

    m_LoadResultBrowser = m_LoadsTabLayout.AddVspBrowser( 110 );
    m_LoadResultBrowser->type( FL_NORMAL_BROWSER );

    m_LoadsTabLayout.GetGroup()->resizable( nullptr );
    m_LoadsTabLayout.GetGroup()->size( m_LoadsTabLayout.GetW(), m_LoadsTabLayout.GetY() - m_LoadsTabLayout.GetStartY() );

    //=== Output Tab ===//
    m_FemTabLayout.SetGroupAndScreen( femTabGroup, this );

    m_FemTabLayout.AddDividerBox( "File Export" );

    m_FemTabLayout.SetFitWidthFlag( false );
    m_FemTabLayout.SetSameLineFlag( true );

    m_FemTabLayout.SetInputWidth( m_FemTabLayout.GetW() - 75 - 55 );

    m_FemTabLayout.SetButtonWidth( 75 );
    m_FemTabLayout.AddButton( m_StlFile, ".stl" );
    m_FemTabLayout.AddOutput( m_StlOutput );
    m_FemTabLayout.SetButtonWidth( m_FemTabLayout.GetRemainX() );
    m_FemTabLayout.AddButton( m_SelectStlFile, "..." );
    m_FemTabLayout.ForceNewLine();

    m_FemTabLayout.SetButtonWidth( 75 );
    m_FemTabLayout.AddButton( m_GmshFile, ".msh" );
    m_FemTabLayout.AddOutput( m_GmshOutput );
    m_FemTabLayout.SetButtonWidth( m_FemTabLayout.GetRemainX() );
    m_FemTabLayout.AddButton( m_SelectGmshFile, "..." );
    m_FemTabLayout.ForceNewLine();

    m_FemTabLayout.AddYGap();

    m_FemTabLayout.SetButtonWidth( 75 );
    m_FemTabLayout.AddButton( m_MassFile, "Mass" );
    m_FemTabLayout.AddOutput( m_MassOutput );
    m_FemTabLayout.SetButtonWidth( m_FemTabLayout.GetRemainX() );
    m_FemTabLayout.AddButton( m_SelectMassFile, "..." );
    m_FemTabLayout.ForceNewLine();

    m_FemTabLayout.AddYGap();

    m_FemTabLayout.SetButtonWidth( 75 );
    m_FemTabLayout.AddButton( m_NastFile, "Nastran" );
    m_FemTabLayout.AddOutput( m_NastOutput );
    m_FemTabLayout.SetButtonWidth( m_FemTabLayout.GetRemainX() );
    m_FemTabLayout.AddButton( m_SelectNastFile, "..." );
    m_FemTabLayout.ForceNewLine();

    m_FemTabLayout.SetButtonWidth( 75 );
    m_FemTabLayout.AddButton( m_NkeyFile, "Nkey" );
    m_FemTabLayout.AddOutput( m_NkeyOutput );
    m_FemTabLayout.SetButtonWidth( m_FemTabLayout.GetRemainX() );
    m_FemTabLayout.AddButton( m_SelectNkeyFile, "..." );
    m_FemTabLayout.ForceNewLine();

    m_FemTabLayout.AddYGap();

    m_FemTabLayout.SetButtonWidth( 75 );
    m_FemTabLayout.AddButton( m_CalcFile, "Calculix" );
    m_FemTabLayout.AddOutput( m_CalcOutput );
    m_FemTabLayout.SetButtonWidth( m_FemTabLayout.GetRemainX() );
    m_FemTabLayout.AddButton( m_SelectCalcFile, "..." );
    m_FemTabLayout.ForceNewLine();
    m_FemTabLayout.AddYGap();

    m_FemTabLayout.SetSameLineFlag( false );
    m_FemTabLayout.SetFitWidthFlag( true );

    m_FemTabLayout.AddDividerBox( "FEM Display" );

    m_FemTabLayout.SetSameLineFlag( true );
    m_FemTabLayout.SetFitWidthFlag( false );
    m_FemTabLayout.SetButtonWidth( m_FemTabLayout.GetW() / 4.0 );

    m_FemTabLayout.AddButton( m_DrawMeshButton, "Draw Mesh" );
    m_FemTabLayout.AddButton( m_ColorElementsButton, "Color Elements" );
    m_FemTabLayout.AddButton( m_ColorByTag, "By Tag" );
    m_FemTabLayout.AddButton( m_ColorByReason, "By Reason" );
    m_FemTabLayout.ForceNewLine();

    m_FemTabLayout.SetFitWidthFlag( true );
    m_FemTabLayout.SetSameLineFlag( false );

    m_ColorByToggleGroup.Init( this );
    m_ColorByToggleGroup.AddButton( m_ColorByTag.GetFlButton() );
    m_ColorByToggleGroup.AddButton( m_ColorByReason.GetFlButton() );

    // Two toggles a row.
    m_FemTabLayout.SetSameLineFlag( true );
    m_FemTabLayout.SetFitWidthFlag( false );
    m_FemTabLayout.SetButtonWidth( m_FemTabLayout.GetW() / 2 );

    m_FemTabLayout.AddButton( m_DrawNodesToggle, "Draw Nodes" );
    m_FemTabLayout.AddButton( m_DrawElementOrientVecToggle, "Draw Element Orientation Vectors" );
    m_FemTabLayout.ForceNewLine();
    m_FemTabLayout.AddButton( m_DrawBCNodesToggle, "Draw BCs" );
    m_FemTabLayout.AddButton( m_DrawConnElemToggle, "Draw Connection Elements" );
    m_FemTabLayout.ForceNewLine();
    m_FemTabLayout.AddYGap();

    m_FemTabLayout.SetSameLineFlag( false );
    m_FemTabLayout.SetFitWidthFlag( true );

    m_FemTabLayout.AddDividerBox( "Element Sets" );

    m_DrawPartSelectBrowser = m_FemTabLayout.AddCheckBrowser( browser_h );
    m_DrawPartSelectBrowser->callback( staticScreenCB, this );

    m_FemTabLayout.AddY( browser_h - m_FemTabLayout.GetStdHeight() );
    m_FemTabLayout.AddYGap();

    m_FemTabLayout.SetSameLineFlag( true );
    m_FemTabLayout.SetFitWidthFlag( false );

    m_FemTabLayout.AddButton( m_DrawAllButton, "Draw All Elements" );
    m_FemTabLayout.AddButton( m_HideAllButton, "Hide All Elements" );


    m_StructureBrowserIndex = 0;
    m_ConnectionBrowserIndex = 0;
    m_ManualPtIndex = -1;

    m_StructureChoiceIndex = 0;

    m_ConnectionStartIndex = 0;
    m_ConnectionEndIndex = 0;

    m_ConnectionStartSurfIndex = 0;
    m_ConnectionEndSurfIndex = 0;

    m_LoadAttachIndex = 0;
    m_LoadPtIndex = -1;
    m_LoadPtChoiceIndex = 0;
    m_LoadPtSurfIndex = 0;
    m_ConnDrawBuildCnt = -1;
}

StructAssemblyScreen::~StructAssemblyScreen()
{
}

void StructAssemblyScreen::CloseCallBack( Fl_Widget *w )
{
    Hide();

    m_ScreenMgr->SetUpdateFlag( true );
}

void StructAssemblyScreen::Show()
{
    TabScreen::Show();
    MarkDOChanged();
    m_ScreenMgr->SetUpdateFlag( true );
}

bool StructAssemblyScreen::Update()
{
    TabScreen::Update();

    FeaAssembly* curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );

    // This makes sure connection DO's are updated.
    // does not need to be called every time, but they aren't in an update path
    // otherwise.
    // Not while the mesh thread is running: FeaAssembly::Update walks every structure in
    // the assembly, which is what the worker is meshing.
    if ( curr_assy && !FeaMeshMgr.GetFeaMeshInProgress() )
    {
        curr_assy->Update();
    }

    UpdateAssemblyTab();
    UpdateStructTab();
    UpdateConnectionTab();
    UpdateLoadAttachTab();
    UpdateDrawPartBrowser();

    if ( !curr_assy )
    {
        return false;
    }

    m_DrawAsMeshButton.Update( curr_assy->m_AssemblySettings.m_DrawAsMeshFlag.GetID() );

    //===== Display Tab Toggle Update =====//
    m_DrawMeshButton.Update( curr_assy->m_AssemblySettings.m_DrawMeshFlag.GetID() );
    m_ColorElementsButton.Update( curr_assy->m_AssemblySettings.m_ColorFacesFlag.GetID() );

    m_ColorByToggleGroup.Update( curr_assy->m_AssemblySettings.m_ColorTagReason.GetID() );

    if ( curr_assy->m_AssemblySettings.m_ColorFacesFlag() )
    {
        m_ColorByToggleGroup.Activate();
    }
    else
    {
        m_ColorByToggleGroup.Deactivate();
    }

    m_DrawNodesToggle.Update( curr_assy->m_AssemblySettings.m_DrawNodesFlag.GetID() );
    m_DrawBCNodesToggle.Update( curr_assy->m_AssemblySettings.m_DrawBCNodesFlag.GetID() );
    m_DrawElementOrientVecToggle.Update( curr_assy->m_AssemblySettings.m_DrawElementOrientVecFlag.GetID() );
    m_DrawConnElemToggle.Update( curr_assy->m_AssemblySettings.m_DrawConnElemFlag.GetID() );

    FeaMeshMgr.UpdateAssemblyDisplaySettings( curr_assy->GetID() );

    string massname = curr_assy->m_AssemblySettings.GetExportFileName( vsp::FEA_MASS_FILE_NAME );
    m_MassOutput.Update( StringUtil::truncateFileName( massname, 40 ).c_str() );
    string nastranname = curr_assy->m_AssemblySettings.GetExportFileName( vsp::FEA_NASTRAN_FILE_NAME );
    m_NastOutput.Update( StringUtil::truncateFileName( nastranname, 40 ).c_str() );
    string nkeyname = curr_assy->m_AssemblySettings.GetExportFileName( vsp::FEA_NKEY_FILE_NAME );
    m_NkeyOutput.Update( StringUtil::truncateFileName( nkeyname, 40 ).c_str() );
    string calculixname = curr_assy->m_AssemblySettings.GetExportFileName( vsp::FEA_CALCULIX_FILE_NAME );
    m_CalcOutput.Update( StringUtil::truncateFileName( calculixname, 40 ).c_str() );
    string stlname = curr_assy->m_AssemblySettings.GetExportFileName( vsp::FEA_STL_FILE_NAME );
    m_StlOutput.Update( StringUtil::truncateFileName( stlname, 40 ).c_str() );
    string gmshname = curr_assy->m_AssemblySettings.GetExportFileName( vsp::FEA_GMSH_FILE_NAME );
    m_GmshOutput.Update( StringUtil::truncateFileName( gmshname, 40 ).c_str() );

    //==== Update File Output Flags ====//
    m_MassFile.Update( curr_assy->m_AssemblySettings.GetExportFileFlag( vsp::FEA_MASS_FILE_NAME )->GetID() );
    m_NastFile.Update( curr_assy->m_AssemblySettings.GetExportFileFlag( vsp::FEA_NASTRAN_FILE_NAME )->GetID() );
    m_NkeyFile.Update( curr_assy->m_AssemblySettings.GetExportFileFlag( vsp::FEA_NKEY_FILE_NAME )->GetID() );
    m_CalcFile.Update( curr_assy->m_AssemblySettings.GetExportFileFlag( vsp::FEA_CALCULIX_FILE_NAME )->GetID() );
    m_StlFile.Update( curr_assy->m_AssemblySettings.GetExportFileFlag( vsp::FEA_STL_FILE_NAME )->GetID() );
    m_GmshFile.Update( curr_assy->m_AssemblySettings.GetExportFileFlag( vsp::FEA_GMSH_FILE_NAME )->GetID() );

    if ( !curr_assy->m_AssemblySettings.GetExportFileFlag( vsp::FEA_NASTRAN_FILE_NAME )->Get() )
    {
        m_NkeyFile.Deactivate();
        m_NkeyOutput.Deactivate();
        m_SelectNkeyFile.Deactivate();
    }
    else
    {
        m_NkeyFile.Activate();
        m_NkeyOutput.Activate();
        m_SelectNkeyFile.Activate();
    }

    return true;
}

void StructAssemblyScreen::UpdateAssemblyTab()
{
    int scroll_pos = m_AssemblySelectBrowser->vposition();
    int h_pos = m_AssemblySelectBrowser->hposition();

    m_AssemblySelectBrowser->clear();
    m_AssemblyIDs.clear();

    m_AssemblySelectBrowser->column_char( ':' );
    m_AssemblySelectBrowser->add( "@b@.NAME" );


    vector< FeaAssembly* > assy_vec = StructureMgr.GetFeaAssemblyVec();
    if ( assy_vec.size() > 0 )
    {
        for ( int i = 0; i < (int)assy_vec.size(); i++ )
        {
            string assy_name = assy_vec[i]->GetName();

            char str[256];
            snprintf( str, sizeof( str ),  "%s", assy_name.c_str() );
            m_AssemblySelectBrowser->add( str );

            m_AssemblyIDs.push_back( assy_vec[i]->GetID() );
        }

        //==== Sync selection with current assembly, which may be changed outside this browser ====//
        int index = StructureMgr.GetCurrAssemblyIndex();
        if ( StructureMgr.ValidFeaAssemblyInd( index ) )
        {
            if ( m_AssemblySelVec.size() != 1 || m_AssemblySelVec[0] != index )
            {
                m_AssemblySelVec.clear();
                m_AssemblySelVec.push_back( index );
            }
        }
        else if ( m_AssemblySelVec.size() == 1 )
        {
            m_AssemblySelVec.clear();
        }

        //==== Repopulate browser with existing selection ====//
        for ( int i = 0; i < ( int )m_AssemblySelVec.size(); i++ )
        {
            if ( StructureMgr.ValidFeaAssemblyInd( m_AssemblySelVec[i] ) )
            {
                // offset by +2 to convert to browser indexing past header row
                m_AssemblySelectBrowser->select( m_AssemblySelVec[i] + 2 );
            }
        }
    }
    else
    {
        m_AssemblySelVec.clear();
    }

    m_AssemblySelectBrowser->vposition( scroll_pos );
    m_AssemblySelectBrowser->hposition( h_pos );
    //==== Scroll to selected item if only one is selected ====//
    if ( m_AssemblySelVec.size() == 1 )
    {
        m_AssemblySelectBrowser->ScrollToLine( m_AssemblySelVec[0] + 2 );
    }


    if ( StructureMgr.ValidFeaAssemblyInd( StructureMgr.GetCurrAssemblyIndex() ) )
    {
        vector < FeaAssembly * > assyVec = StructureMgr.GetFeaAssemblyVec();
        FeaAssembly *curr_assy = assyVec[ StructureMgr.GetCurrAssemblyIndex() ];

        m_AssemblyNameInput.Update( curr_assy->GetName() );

    }
}

void StructAssemblyScreen::UpdateStructTab()
{
    m_FeaStructureChoice.ClearItems();
    m_StructIDs.clear();

    vector < string > names;

    vector< FeaStructure* > structVec = StructureMgr.GetAllFeaStructs();
    for ( int i = 0; i < (int)structVec.size(); i++ )
    {
        string struct_name = structVec[i]->GetName();

        m_FeaStructureChoice.AddItem( struct_name, i );
        m_StructIDs.push_back( structVec[i]->GetID() );
        names.push_back( struct_name );
    }
    m_FeaStructureChoice.UpdateItems();

    m_FeaStructureChoice.SetVal( m_StructureChoiceIndex );


    //==== Structure Browser ====//
    int scroll_pos = m_StructureSelectBrowser->vposition();
    int h_pos = m_StructureSelectBrowser->hposition();
    m_StructureSelectBrowser->clear();

    FeaAssembly* curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );

    if ( !curr_assy )
    {
        return;
    }

    m_StructureSelectBrowser->column_char( ':' );
    m_StructureSelectBrowser->add( "@b@.NAME:@b@.MESH READY:" );

    vector < string > idvec = curr_assy->m_StructIDVec;
    for ( int i = 0; i < idvec.size(); i++ )
    {
        int indx = vector_find_val( m_StructIDs, idvec[i] );

        if ( indx >= 0 )
        {
            string ready( "N" );

            FeaStructure *fea_struct = StructureMgr.GetFeaStruct( idvec[ i ] );

            if ( fea_struct )
            {
                FeaMesh *mesh = FeaMeshMgr.GetMeshPtr( idvec[ i ] );
                if ( mesh )
                {
                    if ( mesh->m_MeshReady )
                    {
                        ready = "Y";
                    }
                }
            }

            char str[256];
            snprintf( str, sizeof( str ),  "%s:%s:", names[indx].c_str(), ready.c_str() );


            m_StructureSelectBrowser->add( str );
        }
    }

    //==== Sync selection with current structure index, which may be changed outside this browser ====//
    int nstruct = m_StructureSelectBrowser->size() - 1;
    if ( m_StructureBrowserIndex >= 0 && m_StructureBrowserIndex < nstruct )
    {
        if ( m_StructureSelVec.size() != 1 || m_StructureSelVec[0] != m_StructureBrowserIndex )
        {
            m_StructureSelVec.clear();
            m_StructureSelVec.push_back( m_StructureBrowserIndex );
        }
    }
    else if ( m_StructureSelVec.size() == 1 )
    {
        m_StructureSelVec.clear();
    }

    //==== Repopulate browser with existing selection ====//
    for ( int i = 0; i < ( int )m_StructureSelVec.size(); i++ )
    {
        if ( m_StructureSelVec[i] >= 0 && m_StructureSelVec[i] < nstruct )
        {
            // offset by +2 to convert to browser indexing past header row
            m_StructureSelectBrowser->select( m_StructureSelVec[i] + 2 );
        }
    }

    m_StructureSelectBrowser->vposition( scroll_pos );
    m_StructureSelectBrowser->hposition( h_pos );
    //==== Scroll to selected item if only one is selected ====//
    if ( m_StructureSelVec.size() == 1 )
    {
        m_StructureSelectBrowser->ScrollToLine( m_StructureSelVec[0] + 2 );
    }
}

template < class T >
static void ActivateIf( T &device, bool on )
{
    if ( on )
    {
        device.Activate();
    }
    else
    {
        device.Deactivate();
    }
}

void StructAssemblyScreen::UpdateConnectionTab()
{
    int scroll_pos = m_ConnectionSelectBrowser->vposition();
    int h_pos = m_ConnectionSelectBrowser->hposition();

    m_ConnectionSelectBrowser->clear();
    m_ConnectionStartChoice.ClearItems();
    m_ConnectionEndChoice.ClearItems();
    m_ConnectionStartSurfIndxChoice.ClearItems();
    m_ConnectionEndSurfIndxChoice.ClearItems();
    m_FixPtIDs.clear();
    m_FixPtStructIDs.clear();

    FeaAssembly* curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );

    if ( !curr_assy )
    {
        return;
    }

    vector < FeaPart* > allfp;
    vector < string > fpstructids;

    curr_assy->GetAllFixPts( allfp, fpstructids );

    for ( int i = 0; i < allfp.size(); i++ )
    {
        string st_name;

        FeaStructure * fea_struct = StructureMgr.GetFeaStruct( fpstructids[i] );
        if ( fea_struct )
        {
            st_name = fea_struct->GetName();
            st_name += "_";

            FeaPart* fp = allfp[i];
            if ( fp )
            {
                st_name += fp->GetName();

                m_FixPtIDs.push_back( fp->GetID() );
                m_FixPtStructIDs.push_back( fea_struct->GetID() );

                m_ConnectionStartChoice.AddItem( st_name, i );
                m_ConnectionEndChoice.AddItem( st_name, i );
            }
        }
    }
    m_ConnectionStartChoice.UpdateItems();
    m_ConnectionEndChoice.UpdateItems();

    m_ConnectionStartChoice.SetVal( m_ConnectionStartIndex );
    m_ConnectionEndChoice.SetVal( m_ConnectionEndIndex );

    if ( m_FixPtIDs.size() > 0 )
    {
        FeaFixPoint *fpstart = dynamic_cast< FeaFixPoint* >( StructureMgr.GetFeaPart( m_FixPtIDs[ m_ConnectionStartIndex ] ) );
        if ( fpstart )
        {
            int num = fpstart->NumFixPoints();

            for ( int i = 0; i < num; i ++ )
            {
                m_ConnectionStartSurfIndxChoice.AddItem( to_string( i ), i );
            }
        }
        m_ConnectionStartSurfIndxChoice.UpdateItems();
        m_ConnectionStartSurfIndxChoice.SetVal( m_ConnectionStartSurfIndex );


        FeaFixPoint* fpend = dynamic_cast< FeaFixPoint* >( StructureMgr.GetFeaPart( m_FixPtIDs[ m_ConnectionEndIndex ] ) );
        if ( fpend )
        {
            int num = fpend->NumFixPoints();

            for ( int i = 0; i < num; i ++ )
            {
                m_ConnectionEndSurfIndxChoice.AddItem( to_string( i ), i );
            }
        }
        m_ConnectionEndSurfIndxChoice.UpdateItems();
        m_ConnectionEndSurfIndxChoice.SetVal( m_ConnectionEndSurfIndex );
    }

    m_ConnectionSelectBrowser->column_char( ':' );
    m_ConnectionSelectBrowser->add( "@b@.START STRUCT:@b@.PT:@b@.INDEX:@b@.END STRUCT:@b@.PT:@b@.INDEX:" );

    vector < FeaConnection* > convec = curr_assy->m_ConnectionVec;
    for ( int i = 0; i < convec.size(); i++ )
    {
        m_ConnectionSelectBrowser->add( convec[i]->MakeLabel().c_str() );

        convec[i]->SetDrawObjHighlight( false );
    }

    if ( m_ConnectionBrowserIndex >= 0 && convec.size() > 0 && m_ConnectionBrowserIndex < convec.size() )
    {
        FeaConnection* curr_conn = convec[ m_ConnectionBrowserIndex ];
        if ( curr_conn )
        {
            curr_conn->SetDrawObjHighlight( true );

            m_ConnTypeChoice.Update( curr_conn->m_ConnType.GetID() );
            m_SpiderModeChoice.Update( curr_conn->m_SpiderMode.GetID() );
            m_SpiderRingsSlider.Update( curr_conn->m_SpiderRings.GetID() );
            m_SpiderRadiusSlider.Update( curr_conn->m_SpiderRadius.GetID() );
            m_BushOrientChoice.Update( curr_conn->m_BushOrientMode.GetID() );
            m_BushOrientXInput.Update( curr_conn->m_BushOrientX.GetID() );
            m_BushOrientYInput.Update( curr_conn->m_BushOrientY.GetID() );
            m_BushOrientZInput.Update( curr_conn->m_BushOrientZ.GetID() );
            m_ManualElemChoice.Update( curr_conn->m_ManualElem.GetID() );

            // Only bush properties can go on a connection.
            m_BushPropChoice.ClearItems();
            m_BushPropIDs.clear();
            vector < FeaProperty* > props = StructureMgr.GetFeaPropertyVec();
            int ibush = -1;
            for ( size_t i = 0; i < props.size(); i++ )
            {
                if ( props[i] && props[i]->m_FeaPropertyType() == vsp::FEA_BUSH )
                {
                    if ( props[i]->GetID() == curr_conn->m_BushPropertyID )
                    {
                        ibush = (int)m_BushPropIDs.size();
                    }
                    m_BushPropChoice.AddItem( props[i]->GetName(), (int)m_BushPropIDs.size() );
                    m_BushPropIDs.push_back( props[i]->GetID() );
                }
            }
            m_BushPropChoice.UpdateItems();
            if ( ibush >= 0 )
            {
                m_BushPropChoice.SetVal( ibush );
            }

            m_ManualPtBrowser->clear();
            m_ManualPtBrowser->column_char( ':' );
            m_ManualPtBrowser->add( "@b@.STRUCT:@b@.MORE CONNECTED POINTS:@b@.INDEX:" );
            for ( size_t i = 0; i < curr_conn->m_ManualPts.size(); i++ )
            {
                const FeaConnPoint &p = curr_conn->m_ManualPts[i];
                FeaStructure* st = StructureMgr.GetFeaStruct( p.m_StructID );
                FeaPart* pt = StructureMgr.GetFeaPart( p.m_FixPtID );
                string line = ( st ? st->GetName() : string( "?" ) ) + ":" + ( pt ? pt->GetName() : string( "?" ) ) + ":" + to_string( p.m_SurfIndex );
                m_ManualPtBrowser->add( line.c_str() );
            }
            if ( m_ManualPtIndex >= (int)curr_conn->m_ManualPts.size() )
            {
                m_ManualPtIndex = (int)curr_conn->m_ManualPts.size() - 1;
            }
            if ( m_ManualPtIndex >= 0 )
            {
                m_ManualPtBrowser->select( m_ManualPtIndex + 2 );
            }

            // Grey out what the connection type doesn't use.
            bool manual = curr_conn->m_ConnType() == vsp::FEA_CONN_MANUAL;
            bool spider = curr_conn->UsesSpider();
            bool bush = curr_conn->UsesBush();
            ActivateIf( m_SpiderModeChoice, spider );
            ActivateIf( m_SpiderRingsSlider, spider && curr_conn->m_SpiderMode() == vsp::FEA_SPIDER_RINGS );
            ActivateIf( m_SpiderRadiusSlider, spider && curr_conn->m_SpiderMode() == vsp::FEA_SPIDER_RADIUS );
            ActivateIf( m_BushPropChoice, bush );
            ActivateIf( m_BushOrientChoice, bush );
            bool vec = bush && curr_conn->m_BushOrientMode() == vsp::FEA_BUSH_ORIENT_VECTOR;
            ActivateIf( m_BushOrientXInput, vec );
            ActivateIf( m_BushOrientYInput, vec );
            ActivateIf( m_BushOrientZInput, vec );
            ActivateIf( m_ManualElemChoice, manual );
            ActivateIf( m_AddManualPtButton, manual );
            ActivateIf( m_DelManualPtButton, manual );
            if ( manual )
            {
                m_ManualPtBrowser->activate();
            }
            else
            {
                m_ManualPtBrowser->deactivate();
            }

            m_FeaConnModeChoice.Update( curr_conn->m_ConMode.GetID() );

            m_TxButton.Update( curr_conn->m_Constraints.GetID() );
            m_TyButton.Update( curr_conn->m_Constraints.GetID() );
            m_TzButton.Update( curr_conn->m_Constraints.GetID() );
            m_RxButton.Update( curr_conn->m_Constraints.GetID() );
            m_RyButton.Update( curr_conn->m_Constraints.GetID() );
            m_RzButton.Update( curr_conn->m_Constraints.GetID() );
        }
    }

    m_ConnectionSelectBrowser->select( m_ConnectionBrowserIndex + 2 );

    m_ConnectionSelectBrowser->vposition( scroll_pos );
    m_ConnectionSelectBrowser->hposition( h_pos );
}

FeaLoadAttach* StructAssemblyScreen::GetCurrLoadAttach()
{
    FeaAssembly* curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );
    if ( curr_assy && m_LoadAttachIndex >= 0 && m_LoadAttachIndex < (int)curr_assy->m_LoadAttachVec.size() )
    {
        return curr_assy->m_LoadAttachVec[ m_LoadAttachIndex ];
    }
    return nullptr;
}

void StructAssemblyScreen::UpdateLoadAttachTab()
{
    int scroll_pos = m_LoadAttachBrowser->vposition();
    int pt_pos = m_LoadPtBrowser->vposition();
    int prop_pos = m_LoadPropBrowser->vposition();
    int result_pos = m_LoadResultBrowser->vposition();

    m_LoadAttachBrowser->clear();
    m_LoadPtBrowser->clear();
    m_LoadPropBrowser->clear();
    m_LoadPropIDs.clear();
    m_LoadResultBrowser->clear();
    m_LoadPtChoice.ClearItems();
    m_LoadPtSurfIndxChoice.ClearItems();

    FeaAssembly* curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );

    if ( !curr_assy )
    {
        return;
    }

    // The fixed points of the assembly, as the Connections tab lists them.
    for ( size_t i = 0; i < m_FixPtIDs.size(); i++ )
    {
        FeaStructure* st = StructureMgr.GetFeaStruct( m_FixPtStructIDs[i] );
        FeaPart* pt = StructureMgr.GetFeaPart( m_FixPtIDs[i] );
        if ( st && pt )
        {
            m_LoadPtChoice.AddItem( st->GetName() + "_" + pt->GetName(), (int)i );
        }
    }
    m_LoadPtChoice.UpdateItems();
    if ( m_LoadPtChoiceIndex >= (int)m_FixPtIDs.size() )
    {
        m_LoadPtChoiceIndex = 0;
    }
    m_LoadPtChoice.SetVal( m_LoadPtChoiceIndex );

    if ( m_LoadPtChoiceIndex < (int)m_FixPtIDs.size() )
    {
        FeaFixPoint* fp = dynamic_cast< FeaFixPoint* >( StructureMgr.GetFeaPart( m_FixPtIDs[ m_LoadPtChoiceIndex ] ) );
        if ( fp )
        {
            for ( int i = 0; i < fp->NumFixPoints(); i++ )
            {
                m_LoadPtSurfIndxChoice.AddItem( to_string( i ), i );
            }
        }
    }
    m_LoadPtSurfIndxChoice.UpdateItems();
    m_LoadPtSurfIndxChoice.SetVal( m_LoadPtSurfIndex );

    static const char* region_names[] = { "Slab X", "Slab Y", "Slab Z", "Slab Vector", "Slab Parent U", "Slab Parent W", "Sphere" };

    m_LoadAttachBrowser->column_char( ':' );
    m_LoadAttachBrowser->add( "@b@.NAME:@b@.POINTS:@b@.PROPS:@b@.REGION" );
    for ( FeaLoadAttach* la : curr_assy->m_LoadAttachVec )
    {
        if ( !la )
        {
            continue;
        }
        string npts = to_string( la->GetLoadPts( curr_assy ).size() );
        if ( la->m_GenFlag() )
        {
            npts += "+gen";
        }
        int ireg = la->m_Region();
        string reg = ( ireg >= 0 && ireg < vsp::FEA_NUM_LOAD_REGIONS ) ? region_names[ ireg ] : "?";
        string line = la->GetName() + ":" + npts + ":" + to_string( la->m_PropertyIDVec.size() ) + ":" + reg;
        m_LoadAttachBrowser->add( line.c_str() );
    }

    if ( m_LoadAttachIndex >= (int)curr_assy->m_LoadAttachVec.size() )
    {
        m_LoadAttachIndex = (int)curr_assy->m_LoadAttachVec.size() - 1;
    }
    if ( m_LoadAttachIndex >= 0 )
    {
        m_LoadAttachBrowser->select( m_LoadAttachIndex + 2 );
    }
    m_LoadAttachBrowser->vposition( scroll_pos );

    FeaLoadAttach* la = GetCurrLoadAttach();

    // Everything below needs a rule.
    vector < GuiDevice* > devs = { &m_DelLoadAttachButton, &m_LoadAttachNameInput, &m_LoadNameFilterInput, &m_LoadPtChoice,
                                   &m_LoadPtSurfIndxChoice, &m_AddLoadPtButton, &m_DelLoadPtButton, &m_LoadGenToggle,
                                   &m_LoadGenPrefixInput, &m_LoadGenSplitToggle, &m_LoadGenChordSlider, &m_LoadRegionChoice,
                                   &m_LoadTolSlider, &m_LoadVecXInput, &m_LoadVecYInput, &m_LoadVecZInput, &m_LoadAutoTolToggle,
                                   &m_LoadAutoTolFactorSlider, &m_LoadMinTolSlider, &m_LoadMaxNodesSlider, &m_LoadSkipFixPtToggle,
                                   &m_LoadRefCChoice };
    if ( !la )
    {
        for ( GuiDevice* d : devs )
        {
            d->Deactivate();
        }
        m_LoadGenGeomPicker.Deactivate();
        m_LoadPtBrowser->deactivate();
        m_LoadPropBrowser->deactivate();
        return;
    }
    for ( GuiDevice* d : devs )
    {
        d->Activate();
    }
    m_LoadPtBrowser->activate();
    m_LoadPropBrowser->activate();

    m_LoadAttachNameInput.Update( la->GetName() );
    m_LoadNameFilterInput.Update( la->m_NameFilter );

    m_LoadPtBrowser->column_char( ':' );
    m_LoadPtBrowser->add( "@b@.STRUCT:@b@.LISTED LOAD POINTS:@b@.INDEX:" );
    for ( const FeaConnPoint &p : la->m_Points )
    {
        FeaStructure* st = StructureMgr.GetFeaStruct( p.m_StructID );
        FeaPart* pt = StructureMgr.GetFeaPart( p.m_FixPtID );
        string line = ( st ? st->GetName() : string( "?" ) ) + ":" + ( pt ? pt->GetName() : string( "?" ) ) + ":" + to_string( p.m_SurfIndex );
        m_LoadPtBrowser->add( line.c_str() );
    }
    if ( m_LoadPtIndex >= (int)la->m_Points.size() )
    {
        m_LoadPtIndex = (int)la->m_Points.size() - 1;
    }
    if ( m_LoadPtIndex >= 0 )
    {
        m_LoadPtBrowser->select( m_LoadPtIndex + 2 );
    }

    m_LoadGenToggle.Update( la->m_GenFlag.GetID() );
    m_LoadGenGeomPicker.SetGeomChoice( la->m_GenGeomID );
    m_LoadGenGeomPicker.Update();
    m_LoadGenPrefixInput.Update( la->m_GenPrefix );
    m_LoadGenSplitToggle.Update( la->m_GenSplitControl.GetID() );
    m_LoadGenChordSlider.Update( la->m_GenChordFrac.GetID() );

    bool gen = la->m_GenFlag();
    if ( gen )
    {
        m_LoadGenGeomPicker.Activate();
    }
    else
    {
        m_LoadGenGeomPicker.Deactivate();
    }
    ActivateIf( m_LoadGenPrefixInput, gen );
    ActivateIf( m_LoadGenSplitToggle, gen );
    ActivateIf( m_LoadGenChordSlider, gen );

    // Only shell and beam properties take load attachments.
    vector < FeaProperty* > props = StructureMgr.GetFeaPropertyVec();
    for ( FeaProperty* prop : props )
    {
        if ( prop && ( prop->m_FeaPropertyType() == vsp::FEA_SHELL || prop->m_FeaPropertyType() == vsp::FEA_BEAM ) )
        {
            string label = prop->GetName() + ( prop->m_FeaPropertyType() == vsp::FEA_SHELL ? "  (shell)" : "  (beam)" );
            m_LoadPropBrowser->add( label.c_str(), vector_contains_val( la->m_PropertyIDVec, prop->GetID() ) ? 1 : 0 );
            m_LoadPropIDs.push_back( prop->GetID() );
        }
    }

    m_LoadRegionChoice.Update( la->m_Region.GetID() );
    m_LoadTolSlider.Update( la->m_Tol.GetID() );
    m_LoadVecXInput.Update( la->m_VecX.GetID() );
    m_LoadVecYInput.Update( la->m_VecY.GetID() );
    m_LoadVecZInput.Update( la->m_VecZ.GetID() );
    m_LoadAutoTolToggle.Update( la->m_AutoTol.GetID() );
    m_LoadAutoTolFactorSlider.Update( la->m_AutoTolFactor.GetID() );
    m_LoadMinTolSlider.Update( la->m_MinTol.GetID() );
    m_LoadMaxNodesSlider.Update( la->m_MaxNodes.GetID() );
    m_LoadSkipFixPtToggle.Update( la->m_SkipFixPtNodes.GetID() );
    m_LoadRefCChoice.Update( la->m_RefC.GetID() );

    bool vec = la->m_Region() == vsp::FEA_LOAD_SLAB_VECTOR;
    ActivateIf( m_LoadVecXInput, vec );
    ActivateIf( m_LoadVecYInput, vec );
    ActivateIf( m_LoadVecZInput, vec );
    bool autotol = gen && la->m_AutoTol();
    ActivateIf( m_LoadAutoTolToggle, gen );
    ActivateIf( m_LoadAutoTolFactorSlider, autotol );
    ActivateIf( m_LoadMinTolSlider, autotol );

    vector < string > notes = FeaMeshMgr.GetLoadAttachNotes( la->GetID() );
    if ( notes.empty() )
    {
        m_LoadResultBrowser->add( "Mesh the assembly, with Draw as Mesh on, to see each point's nodes." );
    }
    for ( const string &n : notes )
    {
        // Warnings in red.  @. stops a leading @ in a name being read as a format code.
        string line = ( n.compare( 0, 8, "Warning:" ) == 0 ? "@C1@." : "@." ) + n;
        m_LoadResultBrowser->add( line.c_str() );
    }

    m_LoadPtBrowser->vposition( pt_pos );
    m_LoadPropBrowser->vposition( prop_pos );
    m_LoadResultBrowser->vposition( result_pos );
}

void StructAssemblyScreen::UpdateDrawPartBrowser()
{
    //==== Draw Part Browser ====//
    int scroll_pos = m_DrawPartSelectBrowser->vposition();
    m_DrawPartSelectBrowser->clear();

    m_DrawBrowserMeshIDVec.clear();
    m_DrawBrowserIndexVec.clear();

    FeaAssembly* curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );

    if ( !curr_assy )
    {
        return;
    }

    vector < string > idvec = curr_assy->m_StructIDVec;
    for ( int i = 0; i < idvec.size(); i++ )
    {
        int indx = vector_find_val( m_StructIDs, idvec[i] );

        FeaMesh *mesh = FeaMeshMgr.GetMeshPtr( idvec[ i ] );

        if ( mesh )
        {
            vector < int > draw_browser_index_vec = mesh->GetDrawBrowserIndexVec();
            vector < string > draw_browser_name_vec = mesh->GetDrawBrowserNameVec();
            vector < bool > draw_element_flag_vec = mesh->GetDrawElementFlagVec();
            vector < bool > draw_cap_flag_vec = mesh->GetDrawCapFlagVec();

            for ( unsigned int j = 0; j < draw_browser_name_vec.size(); j++ )
            {
                m_DrawBrowserMeshIDVec.push_back( idvec[ i ] );
                m_DrawBrowserIndexVec.push_back( j );

                if ( draw_browser_name_vec[j].find( "CAP" ) != std::string::npos )
                {
                    m_DrawPartSelectBrowser->add( draw_browser_name_vec[j].c_str(), draw_cap_flag_vec[draw_browser_index_vec[j]] );
                }
                else
                {
                    m_DrawPartSelectBrowser->add( draw_browser_name_vec[j].c_str(), draw_element_flag_vec[draw_browser_index_vec[j]] );
                }
            }
        }
    }

    m_DrawPartSelectBrowser->vposition( scroll_pos );
}

void StructAssemblyScreen::AddOutputText( const string &text )
{
    Fl::lock();
    if ( text == "CLEAR_TERMINAL" )
    {
        m_ConsoleDisplay->clear();
        m_ConsoleDisplay->clear_history();
    }
    else
    {
        m_ConsoleDisplay->append( text.c_str() );
    }
    Fl::unlock();
}

void StructAssemblyScreen::CallBack( Fl_Widget* w )
{
    assert( m_ScreenMgr );

    Vehicle*  veh = m_ScreenMgr->GetVehiclePtr();

    if ( veh )
    {
    }

    m_AssemblySelectBrowser->HidePopupInput();

    if ( w == m_AssemblySelectBrowser )
    {
        // apply popup rename to curr assy
        if ( m_AssemblySelectBrowser->GetCBReason() == BROWSER_CALLBACK_POPUP_ENTER )
        {
            FeaAssembly* curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );
            if ( curr_assy )
            {
                string name = m_AssemblySelectBrowser->GetPopupValue();
                curr_assy->SetName( name );
            }
        }

        // Select new assy(s)
        m_AssemblySelectBrowser->GetSelected( m_AssemblySelVec );
        for ( int i = ( int )m_AssemblySelVec.size() - 1; i >= 0; i-- )
        {
            if ( m_AssemblySelVec[i] > 0 )
            {
                // offset by -1 to skip header row
                m_AssemblySelVec[i]--;
            }
            else
            {
                // erase index if <= 0 as this is at or below header row
                m_AssemblySelVec.erase( m_AssemblySelVec.begin() + i );
            }
        }

        if ( m_AssemblySelVec.size() == 1 )
        {
            StructureMgr.SetCurrAssemblyIndex( m_AssemblySelVec[0] );
        }
        else
        {
            StructureMgr.SetCurrAssemblyIndex( -1 );
        }

        // structure multi-selection belongs to the previous assembly
        m_StructureSelVec.clear();
        MarkDOChanged();


        // make new popup input
        if ( m_AssemblySelectBrowser->GetCBReason() == BROWSER_CALLBACK_POPUP_OPEN )
        {
            FeaAssembly* curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );
            if ( curr_assy )
            {
                m_AssemblySelectBrowser->InsertPopupInput( curr_assy->GetName(), StructureMgr.GetCurrAssemblyIndex() + 2 );
            }
        }

    }
    else if ( w == m_StructureSelectBrowser )
    {
        m_StructureSelectBrowser->GetSelected( m_StructureSelVec );
        for ( int i = ( int )m_StructureSelVec.size() - 1; i >= 0; i-- )
        {
            if ( m_StructureSelVec[i] > 0 )
            {
                // offset by -1 to skip header row
                m_StructureSelVec[i]--;
            }
            else
            {
                // erase index if <= 0 as this is at or below header row
                m_StructureSelVec.erase( m_StructureSelVec.begin() + i );
            }
        }

        m_StructureBrowserIndex = -1;
        if ( m_StructureSelVec.size() == 1 )
        {
            m_StructureBrowserIndex = m_StructureSelVec[0];
        }
    }
    else if ( w == m_ConnectionSelectBrowser )
    {
        m_ConnectionBrowserIndex = m_ConnectionSelectBrowser->value() - 2;
        m_ManualPtIndex = -1;
    }
    else if ( w == m_ManualPtBrowser )
    {
        m_ManualPtIndex = m_ManualPtBrowser->value() - 2;
    }
    else if ( w == m_LoadAttachBrowser )
    {
        m_LoadAttachIndex = m_LoadAttachBrowser->value() - 2;
        m_LoadPtIndex = -1;
    }
    else if ( w == m_LoadPtBrowser )
    {
        m_LoadPtIndex = m_LoadPtBrowser->value() - 2;
    }
    else if ( w == m_LoadPropBrowser )
    {
        FeaLoadAttach* la = GetCurrLoadAttach();
        if ( la )
        {
            la->m_PropertyIDVec.clear();
            for ( int i = 0; i < (int)m_LoadPropIDs.size(); i++ )
            {
                if ( m_LoadPropBrowser->checked( i + 1 ) )
                {
                    la->m_PropertyIDVec.push_back( m_LoadPropIDs[i] );
                }
            }
            MarkDOChanged();
        }
    }
    else if ( w == m_DrawPartSelectBrowser )
    {
        int selected_index = m_DrawPartSelectBrowser->value();
        bool flag = !!m_DrawPartSelectBrowser->checked( selected_index );
        selected_index--;

        if ( selected_index >= 0 && selected_index < m_DrawBrowserMeshIDVec.size() && m_DrawBrowserMeshIDVec.size() > 0 )
        {
            string id = m_DrawBrowserMeshIDVec[ selected_index ];
            int index = m_DrawBrowserIndexVec[ selected_index ];

            FeaMesh *mesh = FeaMeshMgr.GetMeshPtr( id );

            if ( mesh )
            {
                vector < string > draw_browser_name_vec = mesh->GetDrawBrowserNameVec();
                vector < int > draw_browser_index_vec = mesh->GetDrawBrowserIndexVec();

                if ( draw_browser_name_vec[index].find( "CAP" ) != std::string::npos )
                {
                    mesh->SetDrawCapFlag( draw_browser_index_vec[index], flag );
                }
                else
                {
                    mesh->SetDrawElementFlag( draw_browser_index_vec[index], flag );
                }
            }
        }
    }

    m_ScreenMgr->SetUpdateFlag( true );
}



#ifdef WIN32
DWORD WINAPI feaassy_thread_fun( LPVOID data )
#else
void * feaassy_thread_fun( void *data )
#endif
{
    vector < string > *idvec = ( vector < string > * ) data;

    FeaMeshMgr.MeshUnMeshed( *idvec );

    return 0;
}

void StructAssemblyScreen::LaunchBatchFEAMesh( const vector < string > &idvec )
{
    FeaMeshMgr.SetFeaMeshInProgress( true );

    // Update every structure in the batch here, on the main thread, before the worker
    // starts: GenerateFeaMesh no longer updates them itself.
    for ( int i = 0; i < ( int )idvec.size(); i++ )
    {
        FeaMeshMgr.SetFeaMeshStructID( idvec[i] );
        FeaMeshMgr.UpdateStructure();
    }

    // Copy vector to memory that will persist through duration of meshing process.
    m_BatchIDs = idvec;

    m_FeaMeshProcess.StartThread( feaassy_thread_fun, ( void* ) &m_BatchIDs );
}

void StructAssemblyScreen::GuiDeviceCallBack( GuiDevice* device )
{
    assert( m_ScreenMgr );

    Vehicle*  veh = m_ScreenMgr->GetVehiclePtr();

    if ( !veh )
    {
        return;
    }

    m_AssemblySelectBrowser->HidePopupInput();

    FeaAssembly *curr_assy = nullptr;
    if ( StructureMgr.ValidFeaAssemblyInd( StructureMgr.GetCurrAssemblyIndex() ) )
    {
        curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );
    }

    if ( device == &m_FeaReMeshAllButton )
    {
        if ( curr_assy )
        {
            FeaMeshMgr.CleanupMeshes( curr_assy->m_StructIDVec );
            LaunchBatchFEAMesh( curr_assy->m_StructIDVec );
        }
    }
    else if ( device == &m_FeaMeshUnmeshedButton )
    {
        if ( curr_assy )
        {
            LaunchBatchFEAMesh( curr_assy->m_StructIDVec );
        }
    }
    else if ( device == &m_FeaExportMeshButton )
    {
        if ( curr_assy )
        {
            FeaMeshMgr.ExportAssemblyMesh( curr_assy->GetID() );
        }
    }
    else if ( device == &m_AddAssemblyButton )
    {
        StructureMgr.AddFeaAssembly();
        StructureMgr.SetCurrAssemblyIndex( StructureMgr.NumFeaAssembly() - 1 );
        MarkDOChanged();
    }
    else if ( device == &m_DelAssemblyButton )
    {
        if ( !m_AssemblySelVec.empty() )
        {
            // delete in descending index order so remaining selected indices stay valid
            for ( int i = ( int )m_AssemblySelVec.size() - 1; i >= 0; i-- )
            {
                StructureMgr.DeleteFeaAssembly( m_AssemblySelVec[i] );
            }

            // select the assembly that shifts into the first deleted slot, or the new last assembly
            int index = min( m_AssemblySelVec[0], StructureMgr.NumFeaAssembly() - 1 );
            StructureMgr.SetCurrAssemblyIndex( index );
            m_AssemblySelVec.clear();
            if ( index > -1 )
            {
                m_AssemblySelVec.push_back( index );
            }
        }
        else
        {
            StructureMgr.SetCurrAssemblyIndex( -1 );
        }
        m_StructureSelVec.clear();
        MarkDOChanged();
    }
    else if ( device == &m_AssemblyNameInput )
    {
        if ( curr_assy )
        {
            curr_assy->SetName( m_AssemblyNameInput.GetString() );
            curr_assy->ResetExportFileNames();
        }
    }
    else if ( device == &m_FeaStructureChoice )
    {
        m_StructureChoiceIndex = m_FeaStructureChoice.GetVal();
    }
    else if ( device == &m_AddFeaStructureButton )
    {
        if ( curr_assy )
        {
            curr_assy->AddStructure( m_StructIDs[m_StructureChoiceIndex] );
            // select the added structure so the browser scrolls to it
            m_StructureBrowserIndex = vector_find_val( curr_assy->m_StructIDVec, m_StructIDs[m_StructureChoiceIndex] );
            MarkDOChanged();
        }
    }
    else if ( device == &m_AddAllFeaStructureButton )
    {
        if ( curr_assy )
        {
            for ( int i = 0; i < m_StructIDs.size(); i++ )
            {
                curr_assy->AddStructure( m_StructIDs[i] );

                // Overwrite structure names to match Geom names.  Useful when debugging and creating a large number
                // of structures.
                // FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_StructIDs[i] );
                // string geomid = fea_struct->GetParentGeomID();
                // Geom *g = veh->FindGeom( geomid );
                // fea_struct->SetName( g->GetName() );
            }
            MarkDOChanged();
        }
    }
    else if ( device == &m_DelFeaStructureButton )
    {
        if ( curr_assy )
        {
            if ( !m_StructureSelVec.empty() )
            {
                // collect IDs before deleting so indices stay valid
                vector < string > del_ids;
                for ( int i = 0; i < ( int )m_StructureSelVec.size(); i++ )
                {
                    if ( m_StructureSelVec[i] >= 0 && m_StructureSelVec[i] < ( int )curr_assy->m_StructIDVec.size() )
                    {
                        del_ids.push_back( curr_assy->m_StructIDVec[ m_StructureSelVec[i] ] );
                    }
                }

                for ( int i = 0; i < ( int )del_ids.size(); i++ )
                {
                    curr_assy->DelStructure( del_ids[i] );
                }

                // select the structure that shifts into the first deleted slot, or the new last structure
                m_StructureBrowserIndex = min( m_StructureSelVec[0], ( int )curr_assy->m_StructIDVec.size() - 1 );
                m_StructureSelVec.clear();
                if ( m_StructureBrowserIndex > -1 )
                {
                    m_StructureSelVec.push_back( m_StructureBrowserIndex );
                }
            }
        }
    }
    else if ( device == &m_ConnectionStartChoice )
    {
        m_ConnectionStartIndex = m_ConnectionStartChoice.GetVal();
    }
    else if ( device == &m_ConnectionEndChoice )
    {
        m_ConnectionEndIndex = m_ConnectionEndChoice.GetVal();
    }
    else if ( device == &m_ConnectionStartSurfIndxChoice )
    {
        m_ConnectionStartSurfIndex = m_ConnectionStartSurfIndxChoice.GetVal();
    }
    else if ( device == &m_ConnectionEndSurfIndxChoice )
    {
        m_ConnectionEndSurfIndex = m_ConnectionEndSurfIndxChoice.GetVal();
    }
    else if ( device == &m_AddConnectionButton )
    {
        if ( curr_assy )
        {
            if ( m_ConnectionStartIndex < m_FixPtIDs.size() &&
                 m_ConnectionStartIndex < m_FixPtStructIDs.size() &&
                 m_ConnectionEndIndex < m_FixPtIDs.size() &&
                 m_ConnectionEndIndex < m_FixPtStructIDs.size() )
            {
                curr_assy->AddConnection( m_FixPtIDs[m_ConnectionStartIndex], m_FixPtStructIDs[m_ConnectionStartIndex], m_ConnectionStartSurfIndex,
                                          m_FixPtIDs[m_ConnectionEndIndex], m_FixPtStructIDs[m_ConnectionEndIndex], m_ConnectionEndSurfIndex );
            }
        }
    }
    else if ( device == &m_DelConnectionButton )
    {
        if ( curr_assy )
        {
            curr_assy->DelConnection( m_ConnectionBrowserIndex );
        }
    }
    else if ( device == &m_ConnTypeChoice || device == &m_BushPropChoice || device == &m_AddManualPtButton || device == &m_DelManualPtButton )
    {
        FeaConnection* curr_conn = nullptr;
        if ( curr_assy && m_ConnectionBrowserIndex >= 0 && m_ConnectionBrowserIndex < (int)curr_assy->m_ConnectionVec.size() )
        {
            curr_conn = curr_assy->m_ConnectionVec[ m_ConnectionBrowserIndex ];
        }

        if ( curr_conn && device == &m_ConnTypeChoice )
        {
            // An RBE3 reference takes all six DOF from its independents' translations, so the old default of
            // tying all six on the Connected Point side becomes pin.
            int type = curr_conn->m_ConnType();
            if ( ( type == vsp::FEA_CONN_RBE3 || type == vsp::FEA_CONN_RBE3_CBUSH_RBE3 || type == vsp::FEA_CONN_MANUAL ) &&
                 curr_conn->m_ConMode() == vsp::FEA_BCM_ALL )
            {
                curr_conn->m_ConMode.Set( vsp::FEA_BCM_PIN );
            }
            curr_conn->Update();
        }
        else if ( curr_conn && device == &m_BushPropChoice )
        {
            int i = m_BushPropChoice.GetVal();
            if ( i >= 0 && i < (int)m_BushPropIDs.size() )
            {
                curr_conn->m_BushPropertyID = m_BushPropIDs[i];
            }
        }
        else if ( curr_conn && device == &m_AddManualPtButton )
        {
            if ( m_ConnectionEndIndex < (int)m_FixPtIDs.size() && m_ConnectionEndIndex < (int)m_FixPtStructIDs.size() )
            {
                if ( curr_conn->AddManualPt( m_FixPtIDs[ m_ConnectionEndIndex ], m_FixPtStructIDs[ m_ConnectionEndIndex ], m_ConnectionEndSurfIndex ) )
                {
                    m_ManualPtIndex = (int)curr_conn->m_ManualPts.size() - 1;
                }
                else
                {
                    AddOutputText( "That point is already one of the connection's points.\n" );
                }
            }
        }
        else if ( curr_conn && device == &m_DelManualPtButton )
        {
            curr_conn->DelManualPt( m_ManualPtIndex );
        }
        MarkDOChanged();
    }
    else if ( device == &m_AddLoadAttachButton )
    {
        if ( curr_assy )
        {
            curr_assy->AddLoadAttach();
            m_LoadAttachIndex = (int)curr_assy->m_LoadAttachVec.size() - 1;
            m_LoadPtIndex = -1;
            MarkDOChanged();
        }
    }
    else if ( device == &m_DelLoadAttachButton )
    {
        FeaLoadAttach* la = GetCurrLoadAttach();
        if ( curr_assy && la )
        {
            curr_assy->DelLoadAttach( la->GetID() );
            m_LoadPtIndex = -1;
            MarkDOChanged();
        }
    }
    else if ( device == &m_LoadAttachNameInput )
    {
        FeaLoadAttach* la = GetCurrLoadAttach();
        if ( la )
        {
            la->SetName( m_LoadAttachNameInput.GetString() );
        }
    }
    else if ( device == &m_LoadNameFilterInput )
    {
        FeaLoadAttach* la = GetCurrLoadAttach();
        if ( la )
        {
            la->m_NameFilter = m_LoadNameFilterInput.GetString();
            MarkDOChanged();
        }
    }
    else if ( device == &m_LoadPtChoice )
    {
        m_LoadPtChoiceIndex = m_LoadPtChoice.GetVal();
        m_LoadPtSurfIndex = 0;
    }
    else if ( device == &m_LoadPtSurfIndxChoice )
    {
        m_LoadPtSurfIndex = m_LoadPtSurfIndxChoice.GetVal();
    }
    else if ( device == &m_AddLoadPtButton )
    {
        FeaLoadAttach* la = GetCurrLoadAttach();
        if ( la && m_LoadPtChoiceIndex < (int)m_FixPtIDs.size() )
        {
            if ( la->AddPoint( m_FixPtIDs[ m_LoadPtChoiceIndex ], m_FixPtStructIDs[ m_LoadPtChoiceIndex ], m_LoadPtSurfIndex ) )
            {
                m_LoadPtIndex = (int)la->m_Points.size() - 1;
            }
            else
            {
                AddOutputText( "That point is already one of the rule's load points.\n" );
            }
            MarkDOChanged();
        }
    }
    else if ( device == &m_DelLoadPtButton )
    {
        FeaLoadAttach* la = GetCurrLoadAttach();
        if ( la )
        {
            la->DelPoint( m_LoadPtIndex );
            MarkDOChanged();
        }
    }
    else if ( device == &m_LoadGenGeomPicker )
    {
        FeaLoadAttach* la = GetCurrLoadAttach();
        if ( la )
        {
            string gid = m_LoadGenGeomPicker.GetGeomChoice();
            la->m_GenGeomID = veh->FindGeom( gid ) ? gid : string();
            MarkDOChanged();
        }
    }
    else if ( device == &m_LoadGenPrefixInput )
    {
        FeaLoadAttach* la = GetCurrLoadAttach();
        if ( la )
        {
            la->m_GenPrefix = m_LoadGenPrefixInput.GetString();
            MarkDOChanged();
        }
    }
    else if ( device == &m_SelectStlFile )
    {
        if ( curr_assy )
        {
            string newfile = m_ScreenMgr->FileChooser( "Select .stl file.", "*.stl", vsp::SAVE );
            if ( newfile.compare( "" ) != 0 )
            {
                curr_assy->m_AssemblySettings.SetExportFileName( newfile, vsp::FEA_STL_FILE_NAME );
            }
        }
    }
    else if ( device == &m_SelectMassFile )
    {
        if ( curr_assy )
        {
            string newfile = m_ScreenMgr->FileChooser( "Select mass .txt file.", "*.txt", vsp::SAVE );
            if ( newfile.compare( "" ) != 0 )
            {
                curr_assy->m_AssemblySettings.SetExportFileName( newfile, vsp::FEA_MASS_FILE_NAME );
            }
        }
    }
    else if ( device == &m_SelectNastFile )
    {
        if ( curr_assy )
        {
            string newfile = m_ScreenMgr->FileChooser( "Select NASTRAN .dat file.", "*.dat", vsp::SAVE );
            if ( newfile.compare( "" ) != 0 )
            {
                curr_assy->m_AssemblySettings.SetExportFileName( newfile, vsp::FEA_NASTRAN_FILE_NAME );
            }
        }
    }
    else if ( device == &m_SelectNkeyFile )
    {
        if ( curr_assy )
        {
            string newfile = m_ScreenMgr->FileChooser( "Select NASTRAN key file.", "*.nkey", vsp::SAVE );
            if ( newfile.compare( "" ) != 0 )
            {
                curr_assy->m_AssemblySettings.SetExportFileName( newfile, vsp::FEA_NKEY_FILE_NAME );
            }
        }
    }
    else if ( device == &m_SelectCalcFile  )
    {
        if ( curr_assy )
        {
            string newfile = m_ScreenMgr->FileChooser( "Select Calculix .dat file.", "*.dat", vsp::SAVE );
            if ( newfile.compare( "" ) != 0 )
            {
                curr_assy->m_AssemblySettings.SetExportFileName( newfile, vsp::FEA_CALCULIX_FILE_NAME );
            }
        }
    }
    else if ( device == &m_SelectGmshFile )
    {
        if ( curr_assy )
        {
            string newfile = m_ScreenMgr->FileChooser( "Select .msh file.", "*.msh", vsp::SAVE );
            if ( newfile.compare( "" ) != 0 )
            {
                curr_assy->m_AssemblySettings.SetExportFileName( newfile, vsp::FEA_GMSH_FILE_NAME );
            }
        }
    }

    // A load attachment setting changed: redraw the attachments.  A slider calls back with its own parts,
    // so look at the rules' parms rather than at the device.
    if ( curr_assy )
    {
        string key;
        for ( FeaLoadAttach* la : curr_assy->m_LoadAttachVec )
        {
            if ( la )
            {
                key += la->ParmValueKey() + ";";
            }
        }
        if ( key != m_LoadAttachParmKey )
        {
            m_LoadAttachParmKey = key;
            MarkDOChanged();
        }
    }

    m_ScreenMgr->SetUpdateFlag( true );
}

void StructAssemblyScreen::LoadDrawObjs( vector< DrawObj* > &draw_obj_vec, bool always )
{
    Vehicle* veh = m_ScreenMgr->GetVehiclePtr();

    if ( !veh )
    {
        return;
    }

    if ( IsShown() )
    {
        FeaAssembly *curr_assy = nullptr;
        if ( StructureMgr.ValidFeaAssemblyInd( StructureMgr.GetCurrAssemblyIndex() ) )
        {
            curr_assy = StructureMgr.GetFeaAssembly( StructureMgr.GetCurrAssemblyIndex() );
        }

        if ( curr_assy )
        {
            // This makes sure connection DO's are updated.
            // does not need to be called every time, but they aren't in an update path
            // otherwise.
            curr_assy->Update();

            for ( int i = 0 ; i < ( int )curr_assy->m_ConnectionVec.size() ; i++ )
            {
                FeaConnection* conn = curr_assy->m_ConnectionVec[i];
                if ( conn )
                {
                    if ( FeaMeshMgr.GetAssemblySettingsPtr()->m_DrawAsMeshFlag )
                    {
                        std::vector < DrawObj * > connDO;

                        // Grab version to potentially modify.
                        conn->LoadDrawObjs( connDO );

                        // Modify each point if mesh is ready.
                        FeaMeshMgr.ModifyConnDO( conn, connDO );
                    }

                    // Grab pointers for graphics engine.
                    conn->LoadDrawObjs( draw_obj_vec );
                }
            }

            vector < string > idvec = curr_assy->m_StructIDVec;
            for ( int iid = 0; iid < idvec.size(); iid++ )
            {
                FeaMesh *mesh = FeaMeshMgr.GetMeshPtr( idvec[ iid ] );

                bool drewmesh = false;

                if ( mesh )
                {
                    if ( mesh->m_MeshReady && FeaMeshMgr.GetAssemblySettingsPtr()->m_DrawAsMeshFlag )
                    {
                        mesh->LoadDrawObjs( draw_obj_vec, FeaMeshMgr.GetAssemblySettingsPtr() );

                        drewmesh = true;
                    }
                }

                if ( always || !drewmesh )
                {
                    FeaStructure *fea_struct = StructureMgr.GetFeaStruct( idvec[ iid ] );

                    if ( fea_struct )
                    {
                        vector < FeaPart * > partvec = fea_struct->GetFeaPartVec();
                        for ( unsigned int i = 0; i < ( int ) partvec.size(); i++ )
                        {
                            partvec[ i ]->LoadDrawObjs( draw_obj_vec );
                        }

                        vector < SubSurface * > subsurf_vec = fea_struct->GetFeaSubSurfVec();
                        for ( unsigned int i = 0; i < ( int ) subsurf_vec.size(); i++ )
                        {
                            subsurf_vec[ i ]->LoadDrawObjs( draw_obj_vec );
                        }
                    }
                }
            }

            if ( FeaMeshMgr.GetAssemblySettingsPtr()->m_DrawAsMeshFlag )
            {
                FeaMeshMgr.LoadConnectionDrawObjs( curr_assy, draw_obj_vec );

                // The load attachment results come from the drawing, so show them once it is rebuilt.
                if ( FeaMeshMgr.GetConnDrawBuildCnt() != m_ConnDrawBuildCnt )
                {
                    m_ConnDrawBuildCnt = FeaMeshMgr.GetConnDrawBuildCnt();
                    m_ScreenMgr->SetUpdateFlag( true );
                }
            }
        }
    }
}

void StructAssemblyScreen::MarkDOChanged()
{
    vector< DrawObj* > draw_obj_vec;
    LoadDrawObjs( draw_obj_vec, true );

    for ( int i = 0; i < draw_obj_vec.size(); i++ )
    {
        draw_obj_vec[i]->m_GeomChanged = true;
    }
}

bool StructAssemblyScreen::GetVisBndBox( BndBox &bbox )
{
    bool anyvisible = false;

    vector< DrawObj* > draw_obj_vec;
    LoadDrawObjs( draw_obj_vec );

    for(int j = 0; j < (int)draw_obj_vec.size(); j++)
    {
        if(draw_obj_vec[j]->m_Visible)
        {
            bbox.Update( draw_obj_vec[j]->m_PntVec );
            bbox.Update( draw_obj_vec[j]->m_PntMesh );
            anyvisible = true;
        }
    }

    return anyvisible;
}
