//
// This file is released under the terms of the NASA Open Source Agreement (NOSA)
// version 1.3 as detailed in the LICENSE file which accompanies this software.
//
//
//////////////////////////////////////////////////////////////////////

#include "VSP_Geom_API.h"
#include "APIErrorMgr.h"
#include "APITestSuite.h"
#include <float.h>
#include "Vec3d.h"
#include "Vehicle.h"
#include "VehicleMgr.h"
#include <fstream>
#include <set>
#include <sstream>

//Default tolerance to use for tests.  Most calculations are done as doubles and choosing single precision FLT_MIN gives some allowance for precision stackup in calculations
#define TEST_TOL FLT_MIN

//==== Test Geometry Creation ====//
void APITestSuite::CheckSetup()
{

    printf( "APITestSuite::CheckSetup()\n" );
    vsp::VSPCheckSetup();
    if ( vsp::ErrorMgr.PopErrorAndPrint( stdout ) )
    {
        TEST_FAIL( "VSPCheckSetup ERROR" );    // if this happens something is very wrong
    }
}
//==== Test Geometry Creation ====//
void APITestSuite::CreateGeometry()
{
    printf( "APITestSuite::CreateGeometry()\n" );
    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    vector<string> types = vsp::GetGeomTypes( );
    TEST_ASSERT( types.size() != 0 );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== A conformal geom is a modifier rather than a standalone component.  It
    //==== has to be given a parent that owns a surface for it to conform to, so
    //==== the pod created on the first pass is held onto for that purpose.
    string conformal_parent;

    printf( "\t[geom_id]\t[geom_name]\n" );
    for ( unsigned int i_geom_type = 0; i_geom_type < types.size(); i_geom_type++ )
    {
        string parent_id;
        if ( types[i_geom_type] == "CONFORMAL" )
        {
            TEST_ASSERT( !conformal_parent.empty() );
            parent_id = conformal_parent;
        }

        //==== Create geometry =====//
        string geom_id = vsp::AddGeom( types[i_geom_type], parent_id );
        printf( "\t%s", geom_id.c_str() );
        TEST_ASSERT( geom_id != "NONE" );        //AddGeom returns the string NONE when it refuses to create the geom
        TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

        if ( types[i_geom_type] == "POD" )
        {
            conformal_parent = geom_id;
        }

        //==== Set Name ====//
        string geom_name = string( "TestGeom_" ) + types[i_geom_type];
        if ( types[i_geom_type] == "CLONE" )
        {
            //==== A Clone names itself and refuses a name until AutoName is off ====//
            vsp::SetGeomName( geom_id, geom_name );
            TEST_ASSERT( vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
            TEST_ASSERT( vsp::GetGeomName( geom_id ) != geom_name )
            vsp::SetParmVal( geom_id, "AutoName", "Behavior", 0.0 );
        }
        vsp::SetGeomName( geom_id, geom_name );
        printf( "\t%s\n", geom_name.c_str() );
        TEST_ASSERT( vsp::GetGeomName( geom_id ) == geom_name )
        TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

        //==== Check to make sure it got added to the list ====//
        vector<string> geoms = vsp::FindGeoms();
        TEST_ASSERT( geoms.size() == i_geom_type + 1 );
        TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    }
    printf( "\n" );

    //==== Save Vehicle to File ====//
    string fname = "apitest_CreateGeometry.vsp3";
    vsp::WriteVSPFile( fname );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
}

void APITestSuite::CopyPasteSetTest()
{
    //Set up
    printf("APITestSuite::CopyPasteSet()\n");
    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    //Create Geoms
    string fname = "apitest_CreateGeometry.vsp3";
    vsp::ReadVSPFile( fname );

    //Make a string vector
    vector < string > geom_ids = vsp::FindGeoms();

    //Indexes for copy and paste
    const int copy_set_index = 5;
    const int paste_set_index = 6;

    //Fill up geom copy index with 50% true 50% false
    for ( int i = 0; i < ( int )geom_ids.size(); i++ )
    {
        if (i % 2 == 0)
        {
            vsp::SetSetFlag( geom_ids[i], copy_set_index, true );
        }
        else
        {
            vsp::SetSetFlag( geom_ids[i], copy_set_index, false );
        }
    }

    //Execute the CopyPasteSet()
    vsp::CopyPasteSet(copy_set_index, paste_set_index);

    //Go thro the paste index and see if results match what copy index should have
    for ( int i = 0; i < ( int )geom_ids.size(); i++ )
    {
        if ( i % 2 == 0 )
        {
            TEST_ASSERT( vsp::GetSetFlag( geom_ids[i], paste_set_index ) == true );
        }
        else
        {
            TEST_ASSERT( vsp::GetSetFlag( geom_ids[i], paste_set_index ) == false );
        }
    }

    //Test values for other tests
    const int test_set_index = 7;
    const string set_test_name = "TEST SET";
    const bool test_bool_state = true;

    //Every even numbered geom was flagged into the copy set above, and the paste
    //set is a copy of it.  Deriving the expected membership from the number of
    //geoms keeps this from going stale every time a geom type is added, which is
    //what happened to the fixed count of six that used to be here.
    const int num_geoms_in_set = ( ( int )geom_ids.size() + 1 ) / 2;

    //Test SetSetName / GetSetName
    vsp::SetSetName( test_set_index, set_test_name);
    printf("%s  \n", vsp::GetSetName(test_set_index).c_str());
    TEST_ASSERT(vsp::GetSetName(test_set_index) == set_test_name);
    TEST_ASSERT(!vsp::ErrorMgr.PopErrorAndPrint(stdout));    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //Test GetGeomSetAtIndex
    vector <string> copy_test_sets = vsp::GetGeomSetAtIndex(copy_set_index);
    vector <string> paste_test_sets = vsp::GetGeomSetAtIndex(paste_set_index);

    TEST_ASSERT((int)copy_test_sets.size() == num_geoms_in_set);
    TEST_ASSERT((int)paste_test_sets.size() == num_geoms_in_set);

    //Test GetSetIndex
    TEST_ASSERT(vsp::GetSetIndex(set_test_name) == test_set_index);
    TEST_ASSERT(!vsp::ErrorMgr.PopErrorAndPrint(stdout));    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //Test SetSetFlag
    vsp::SetSetFlag(geom_ids[0], paste_set_index, !test_bool_state);
    TEST_ASSERT(!vsp::ErrorMgr.PopErrorAndPrint(stdout));    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //Test GetSetFlag
    TEST_ASSERT(vsp::GetSetFlag(geom_ids[0], paste_set_index) == !test_bool_state);
    TEST_ASSERT(!vsp::ErrorMgr.PopErrorAndPrint(stdout));    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
}

void APITestSuite::ChangePodParams()
{
    printf( "APITestSuite::ChangePodParams()\n" );
    // make sure setup works
    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Pod Geom =====//
    string pod_id = vsp::AddGeom( "POD" );
    TEST_ASSERT( pod_id.c_str() != nullptr );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Set Name ====//
    string pod_name = "Pod";
    vsp::SetGeomName( pod_id, pod_name );
    TEST_ASSERT( vsp::GetGeomName( pod_id ) == pod_name )
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change Length with TWO step method: step 1 - GetParm(), step 2 - SetParmValUpdate()
    double len_val = 7.0;
    string len_id = vsp::GetParm( pod_id, "Length", "Design" );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( len_id, len_val ), len_val, TEST_TOL );    //tests SetParmValUpdate)
    TEST_ASSERT_DELTA( vsp::GetParmVal( len_id ), len_val, TEST_TOL );                //tests GetParmVal
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change Finess Ratio with ONE step method: SetParmValUpdate()
    double finess_val = 10;
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "FineRatio", "Design", finess_val ), finess_val, TEST_TOL ) ;
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change X Location  with ONE step method: SetParmValUpdate()
    double x_loc_val = 3.0;
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "X_Rel_Location", "XForm", x_loc_val ), x_loc_val, TEST_TOL ) ;
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change Y Location  with ONE step method: SetParmValUpdate()
    double y_loc_val = 1.0;
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "Y_Rel_Location", "XForm", y_loc_val ), y_loc_val, TEST_TOL ) ;
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change Z Location  with ONE step method: SetParmValUpdate()
    double z_loc_val = 4.2;
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "Z_Rel_Location", "XForm", z_loc_val ), z_loc_val, TEST_TOL ) ;
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change Symmetry =====//
    string sym_flag_id = vsp::GetParm( pod_id, "Sym_Planar_Flag", "Sym" );
    vsp::SetParmValUpdate( sym_flag_id, vsp::SYM_XZ  );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Save Vehicle to File ====//
    string fname = "apitest_ChangePodParams.vsp3";
    vsp::WriteVSPFile( fname );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
}

//==== Use Case 1 =====//
void APITestSuite::CopyPasteGeometry()
{
    printf( "APITestSuite::CopyPasteGeometry()\n" );
    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    vector<string> types = vsp::GetGeomTypes( );
    TEST_ASSERT( types.size() != 0 );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Fuselage Geom =====//
    string fuse_id = vsp::AddGeom( "FUSELAGE" );
    TEST_ASSERT( fuse_id.c_str() != nullptr );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Pod Geom and set some parameters =====//
    string first_pod_id = vsp::AddGeom( "POD", fuse_id );
    TEST_ASSERT( first_pod_id.c_str() != nullptr );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change First Pod Parameters (name, length, finess ratio, y location, x location, symmetry) ====//
    string pod_name = "Pod";
    vsp::SetGeomName( first_pod_id, pod_name );
    //    test that the parameters got set within the TEST_TOL tolerance
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  first_pod_id, "Length", "Design", 7.0 ), 7.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( first_pod_id, "FineRatio", "Design", 10.0 ), 10.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( first_pod_id, "X_Rel_Location", "XForm", 3.0 ), 3.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( first_pod_id, "Y_Rel_Location", "XForm", 1.0 ), 1.0, TEST_TOL );
    vsp::SetParmValUpdate( first_pod_id, "Sym_Planar_Flag", "Sym", vsp::SYM_XZ  );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Copy/Paste Pod Geom =====//
    vsp::CopyGeomToClipboard( first_pod_id );                // copy pod to clipboard
    vsp::PasteGeomClipboard( first_pod_id );                    // Make fuse_id parent
    vsp::SetGeomName( first_pod_id, "Original_Pod" );            // change name of first pod so that the newly paasted pod can be found by searching for the name "Pod"
    string second_pod_id = vsp::FindGeom( "Pod", 0 );    // search for the copied pod
    TEST_ASSERT( second_pod_id != "" );                // assert if the 2nd pod was not found (copy/paste operation FAILED)
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    // set name of second pod to something unique
    vsp::SetGeomName( second_pod_id, "Second_Pod" );    // change the name of the second pod to something more descriptive
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change Second Pod Parameters (name, y location, z location, symmetry) ====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( second_pod_id, "Y_Rel_Location", "XForm", 0.0 ), 0.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( second_pod_id, "Z_Rel_Location", "XForm", 1.0 ), 1.0, TEST_TOL );
    vsp::SetParmVal( second_pod_id, "Sym_Planar_Flag", "Sym", 0 );    // no symmetry
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Check Second pod has the same length, finess ratio, and x location as the first ====//
    TEST_ASSERT_DELTA( vsp::GetParmVal( first_pod_id, "Length", "Design"  ), vsp::GetParmVal( second_pod_id, "Length", "Design" ), TEST_TOL );
    TEST_ASSERT_DELTA( vsp::GetParmVal( first_pod_id, "FineRatio", "Design" ), vsp::GetParmVal( second_pod_id, "FineRatio", "Design" ), TEST_TOL );
    TEST_ASSERT_DELTA( vsp::GetParmVal( first_pod_id, "X_Rel_Location", "XForm" ), vsp::GetParmVal( second_pod_id, "X_Rel_Location", "XForm" ), TEST_TOL );

    //==== Save Vehicle to File ====//
    string fname = "apitest_CopyPasteGeometry.vsp3";
    vsp::WriteVSPFile( fname );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

}

// Test of analysis manager
void APITestSuite::CheckAnalysisMgr()
{
    printf( "APITestSuite::CheckAnalysisMgr()\n" );
    unsigned int n_analysis = ( unsigned int )vsp::GetNumAnalysis();
    std::vector < std::string > analysis_names = vsp::ListAnalysis();
    printf( "    Analyses found: %u\n", n_analysis );
    printf( "\t[analysis_name]\n" );
    printf( "\t\t%-20s%s\t%s\n", "[input_name]", "[type]", "[#]" );
    for ( unsigned int i_analysis = 0; i_analysis < n_analysis; i_analysis++ )
    {
        // print out name
        printf( "\t%s\n", analysis_names[i_analysis].c_str() );

        // get input names
        vector < string > input_names = vsp::GetAnalysisInputNames( analysis_names[i_analysis] );
        for ( unsigned int i_input_name = 0; i_input_name < input_names.size(); i_input_name++ )
        {
            int current_input_type = vsp::GetAnalysisInputType( analysis_names[i_analysis], input_names[i_input_name] );
            int current_input_num_data = vsp::GetNumAnalysisInputData( analysis_names[i_analysis], input_names[i_input_name] );

            // print out name and type enumeration
            printf( "\t\t%-20s%d\t\t%d", input_names[i_input_name].c_str(), current_input_type, current_input_num_data );

            // ASSERT if an invalid type is found
            TEST_ASSERT( current_input_type != vsp::INVALID_TYPE );

            printf( "\n" );
        }

    }
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "\n" );
}

void APITestSuite::TestAnalysesWithPod()
{
    printf( "APITestSuite::TestAnalysesWithPod()\n" );

    // make sure setup works
    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Pod Geom and set some parameters =====//
    string pod_id = vsp::AddGeom( "POD" );
    TEST_ASSERT( pod_id.c_str() != nullptr );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Change Pod Parameters (name, length, finess ratio, y location, x location, symmetry) ====//
    string pod_name = "Pod_Test";
    vsp::SetGeomName( pod_id, pod_name );
    //    test that the parameters got set within the TEST_TOL tolerance
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  pod_id, "Length", "Design", 7.0 ), 7.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "FineRatio", "Design", 10.0 ), 10.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "X_Rel_Location", "XForm", 3.0 ), 3.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "Y_Rel_Location", "XForm", 1.0 ), 1.0, TEST_TOL );
    vsp::SetParmValUpdate( pod_id, "Sym_Planar_Flag", "Sym", vsp::SYM_XZ  );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Save Vehicle to File ====//
    string fname = "apitest_TestAnalysesWithPod.vsp3";
    vsp::WriteVSPFile( fname );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Analysis: CompGeom ====//
    string analysis_name = "CompGeom";
    printf( "\t%s\n", analysis_name.c_str() );

    // Set defaults
    vsp::SetAnalysisInputDefaults( analysis_name );

    // list inputs, type, and current values
    vsp::PrintAnalysisInputs( analysis_name );

    // Execute
    printf( "\n\t\tExecuting..." );
    string results_id = vsp::ExecAnalysis( analysis_name );
    TEST_ASSERT( results_id.size() > 0 );
    printf( "COMPLETE\n\n" );

    // Get & Display Results

    vsp::PrintResults( results_id );

    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

}

void APITestSuite::TestDXFExport()
{
    printf( "APITestSuite::TestDXFExport()\n" );

    // make sure setup works
    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    //==== Add Wing Geom and set some parameters =====//
    string wing_id = vsp::AddGeom( "WING" );
    TEST_ASSERT( wing_id.c_str() != nullptr );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "TotalSpan", "WingGeom", 30.0 ), 30.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "LECluster", "WingGeom", 0.1 ), 0.1, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "TECluster", "WingGeom", 2.0 ), 2.0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Fuselage Geom and set some parameters =====//
    string fus_id = vsp::AddGeom( "FUSELAGE" );
    TEST_ASSERT( fus_id.c_str() != nullptr );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  fus_id, "X_Rel_Location", "XForm", -9.0 ), -9.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  fus_id, "Z_Rel_Location", "XForm", -1.0 ), -1.0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Test Default 3D DXF Export =====//
    ExportFile( "TestDXF_3D_API.dxf", vsp::SET_ALL, vsp::EXPORT_DXF );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    string geom_id = vsp::FindContainer( "Vehicle", 0 );

    //==== Test Default 2D 4 View DXF Export =====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "DimFlag", "DXFSettings" ), vsp::SET_2D ), vsp::SET_2D, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    ExportFile( "TestDXF_2D_4View_API.dxf", vsp::SET_ALL, vsp::EXPORT_DXF );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== 2D 1 View DXF Export ====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "ViewType", "DXFSettings" ), vsp::VIEW_1 ), vsp::VIEW_1, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "TopLeftView", "DXFSettings" ), vsp::VIEW_BOTTOM ), vsp::VIEW_BOTTOM, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "TopLeftRotation", "DXFSettings" ), vsp::ROT_90 ), vsp::ROT_90, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    ExportFile( "TestDXF_2D_1View_API.dxf", vsp::SET_ALL, vsp::EXPORT_DXF );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== 2D 2 Horizontal View DXF Export ====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "ViewType", "DXFSettings" ), vsp::VIEW_2HOR ), vsp::VIEW_2HOR, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "TopRightView", "DXFSettings" ), vsp::VIEW_RIGHT ), vsp::VIEW_RIGHT, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "TopRightRotation", "DXFSettings" ), vsp::ROT_270 ), vsp::ROT_270, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    ExportFile( "TestDXF_2D_2HView_API.dxf", vsp::SET_ALL, vsp::EXPORT_DXF );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== 2D 2 Vertical View DXF Export ====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "ViewType", "DXFSettings" ), vsp::VIEW_2VER ), vsp::VIEW_2VER, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "BottomLeftView", "DXFSettings" ), vsp::VIEW_REAR ), vsp::VIEW_REAR, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "BottomLeftRotation", "DXFSettings" ), vsp::ROT_0 ), vsp::ROT_0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    ExportFile( "TestDXF_2D_2VView_API.dxf", vsp::SET_ALL, vsp::EXPORT_DXF );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Open Each DXF File In A Viewer To Verify ====//
    printf( "-> COMPLETE: Open Each DXF File In A DXF Viewer To Verify \n" );

    // Final check for errors
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "\n" );
}

void APITestSuite::TestSVGExport()
{
    printf( "APITestSuite::TestSVGExport()\n" );

    printf( "->Generating geometries...\n" );

    // make sure setup works
    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    //==== Add Wing Geom and set some parameters =====//
    string wing_id = vsp::AddGeom( "WING" );
    TEST_ASSERT( wing_id.c_str() != nullptr );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "TotalSpan", "WingGeom", 30.0 ), 30.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "LECluster", "WingGeom", 0.1 ), 0.1, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "TECluster", "WingGeom", 2.0 ), 2.0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Fuselage Geom and set some parameters =====//
    string fus_id = vsp::AddGeom( "FUSELAGE" );
    TEST_ASSERT( fus_id.c_str() != nullptr );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  fus_id, "X_Rel_Location", "XForm", -9.0 ), -9.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  fus_id, "Z_Rel_Location", "XForm", -1.0 ), -1.0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    string geom_id = vsp::FindContainer( "Vehicle", 0 );

    //==== Manually Add Scale Bar ====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "LenUnit", "SVGSettings" ), vsp::LEN_IN ), vsp::LEN_IN, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "Scale", "SVGSettings" ), 30.0 ), 30.0, TEST_TOL );

    //==== Test Default 4 View SVG Export =====//
    ExportFile( "TestSVG_4View_API.svg", vsp::SET_ALL, vsp::EXPORT_SVG );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "--> 4 View SVG Export Saved To: TestSVG_4View_API.svg \n" );

    //==== 1 View SVG Export ====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "ViewType", "SVGSettings" ), vsp::VIEW_1 ), vsp::VIEW_1, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "TopLeftView", "SVGSettings" ), vsp::VIEW_BOTTOM ), vsp::VIEW_BOTTOM, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "TopLeftRotation", "SVGSettings" ), vsp::ROT_0 ), vsp::ROT_0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    ExportFile( "TestSVG_1View_API.svg", vsp::SET_ALL, vsp::EXPORT_SVG );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "--> 1 View SVG Export Saved To: TestSVG_1View_API.svg \n" );

    //==== 2 Horizontal View SVG Export ====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "ViewType", "SVGSettings" ), vsp::VIEW_2HOR ), vsp::VIEW_2HOR, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "TopRightView", "SVGSettings" ), vsp::VIEW_RIGHT ), vsp::VIEW_RIGHT, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "TopRightRotation", "SVGSettings" ), vsp::ROT_0 ), vsp::ROT_0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    ExportFile( "TestSVG_2HView_API.svg", vsp::SET_ALL, vsp::EXPORT_SVG );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "--> 2 Horizontal View SVG Export Saved To: TestSVG_2HView_API.svg \n" );

    //==== 2 Vertical View SVG Export ====//
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "ViewType", "SVGSettings" ), vsp::VIEW_2VER ), vsp::VIEW_2VER, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "BottomLeftView", "SVGSettings" ), vsp::VIEW_FRONT ), vsp::VIEW_FRONT, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( geom_id, "BottomLeftRotation", "SVGSettings" ), vsp::ROT_0 ), vsp::ROT_0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    ExportFile( "TestSVG_2VView_API.svg", vsp::SET_ALL, vsp::EXPORT_SVG );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "--> 2 Vertical View SVG Export Saved To: TestSVG_2VView_API.svg \n" );

    //==== Open Each SVG File In A Viewer To Verify ====//
    printf( "-> COMPLETE: Open Each SVG File In A SVG Viewer To Verify \n" );

    // Final check for errors
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "\n" );
}

void APITestSuite::TestFacetExport()
{
    printf( "APITestSuite::TestFacetExport()\n" );

    // make sure setup works
    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    //==== Add Pod Geom and set some parameters =====//
    string pod_id = vsp::AddGeom( "POD" );
    TEST_ASSERT( pod_id.c_str() != nullptr );


    //==== Add SubSurfaces and set some parameters ====/
    string subsurf_ellipse_id = vsp::AddSubSurf( pod_id, vsp::SS_ELLIPSE, 0 );
    TEST_ASSERT( subsurf_ellipse_id.c_str() != nullptr );

    string subsurf_rectangle_id = vsp::AddSubSurf( pod_id, vsp::SS_RECTANGLE, 0 );
    TEST_ASSERT( subsurf_rectangle_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( subsurf_rectangle_id, "Center_U", "SS_Rectangle" ), 0.6 ), 0.6, TEST_TOL );


    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== CFDMesh Method Facet Export =====//
    vsp::SetComputationFileName( vsp::CFD_FACET_TYPE, "TestCFDMeshFacet_API.facet" );

    printf( "\tComputing CFDMesh..." );

    vsp::ComputeCFDMesh( vsp::SET_ALL, vsp::SET_NONE, vsp::CFD_FACET_TYPE );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    printf( "COMPLETE\n" );

    //==== MeshGeom Method Facet Export =====//
    printf( "\tComputing MeshGeom..." );

    ExportFile( "TestMeshGeomFacet_API.facet", vsp::SET_ALL, vsp::EXPORT_FACET );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    printf( "COMPLETE\n" );

    // Final check for errors
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "\n" );
}

void APITestSuite::TestAirfoilExportStations()
{
    printf( "APITestSuite::TestAirfoilExportStations()\n" );

    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    vsp::ErrorMgr.PopErrorAndPrint( stdout );

    //==== A wing whose section clusters its tessellation toward both ends ====//
    string wing_id = vsp::AddGeom( "WING" );
    vsp::SetParmVal( wing_id, "InCluster", "XSec_1", 0.2 );
    vsp::SetParmVal( wing_id, "OutCluster", "XSec_1", 0.2 );
    vsp::Update();

    vector < double > utess, wtess;
    vsp::GetUWTess01( wing_id, 0, utess, wtess );

    //==== Export its airfoils by a bare file name ====//
    string fname = "apitest_AirfoilStations.csv";
    vsp::ExportFile( fname, vsp::SET_ALL, vsp::EXPORT_SELIG_AIRFOIL );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    vector < double > uexport;
    vector < string > files;
    std::ifstream meta( fname.c_str() );
    string line;
    while ( std::getline( meta, line ) )
    {
        if ( line.find( "Global u Value, " ) == 0 )
        {
            uexport.push_back( std::stod( line.substr( 16 ) ) );
        }
        else if ( line.find( "Airfoil File Name, " ) == 0 )
        {
            files.push_back( line.substr( 19 ) );
        }
    }
    meta.close();

    //==== Each airfoil is at a drawn station, between the end caps ====//
    TEST_ASSERT( uexport.size() > 2 );
    int nmatch = 0;
    for ( int i = 0; i < ( int ) uexport.size(); i++ )
    {
        for ( int j = 0; j < ( int ) utess.size(); j++ )
        {
            if ( std::abs( uexport[i] - utess[j] ) < 1e-5 )
            {
                nmatch++;
                break;
            }
        }
    }
    TEST_ASSERT( nmatch == ( int ) uexport.size() );

    //==== The airfoil files are beside the metadata file ====//
    for ( int i = 0; i < ( int ) files.size(); i++ )
    {
        std::ifstream af( files[i].c_str() );
        TEST_ASSERT( af.good() );
        af.close();
        remove( files[i].c_str() );
    }
    remove( fname.c_str() );
}

void APITestSuite::TestFailedReadKeepsModel()
{
    printf( "APITestSuite::TestFailedReadKeepsModel()\n" );

    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    vsp::ErrorMgr.PopErrorAndPrint( stdout );

    //==== A Pod whose Length drives its FineRatio through a link ====//
    string pod_id = vsp::AddGeom( "POD" );
    vsp::Update();
    string len_id = vsp::GetParm( pod_id, "Length", "Design" );
    string fine_id = vsp::GetParm( pod_id, "FineRatio", "Design" );
    string link_id = vsp::AddParmLink( len_id, fine_id );
    vsp::SetParmLinkOffsetFlag( link_id, false );
    vsp::SetParmVal( len_id, 7.0 );
    vsp::Update();
    TEST_ASSERT_DELTA( vsp::GetParmVal( fine_id ), 7.0, TEST_TOL );

    //==== Reading a file that is not a model fails ====//
    string fname = "apitest_NotAModel.vsp3";
    {
        std::ofstream bad( fname.c_str() );
        bad << "not a vsp3 XML document";
    }
    vsp::ReadVSPFile( fname );
    TEST_ASSERT( vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    //==== The model is untouched and its link still works ====//
    TEST_ASSERT( vsp::FindGeoms().size() == 1 );
    vsp::SetParmVal( len_id, 9.0 );
    vsp::Update();
    TEST_ASSERT_DELTA( vsp::GetParmVal( fine_id ), 9.0, TEST_TOL );

    //==== File > Open's read, which replaces the model, leaves it and its name alone too ====//
    Vehicle* veh = VehicleMgr.GetVehicle();
    string model_name = veh->GetVSP3FileName();
    TEST_ASSERT( veh->ReadXMLFile( fname, true ) != 0 );
    TEST_ASSERT( vsp::FindGeoms().size() == 1 );
    TEST_ASSERT( veh->GetVSP3FileName() == model_name );

    remove( fname.c_str() );
}

void APITestSuite::TestSaveLoad()
{
    printf( "APITestSuite::TestSaveLoad()\n" );

    // make sure setup works
    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Wing Geom and set some parameters =====//
    string wing_id = vsp::AddGeom( "WING" );
    TEST_ASSERT( wing_id.c_str() != nullptr );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "TotalSpan", "WingGeom", 30.0 ), 30.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "LECluster", "WingGeom", 0.1 ), 0.1, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  wing_id, "TECluster", "WingGeom", 2.0 ), 2.0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Fuselage Geom and set some parameters =====//
    string fus_id = vsp::AddGeom( "FUSELAGE" );
    TEST_ASSERT( fus_id.c_str() != nullptr );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  fus_id, "X_Rel_Location", "XForm", -9.0 ), -9.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate(  fus_id, "Z_Rel_Location", "XForm", -1.0 ), -1.0, TEST_TOL );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Save Vehicle to File ====//
    printf( "Saving VSP model\n" );
    string fname = "apitest_SaveLoad.vsp3";
    vsp::WriteVSPFile( fname );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Reset Geometry ====//
    printf( "Resetting VSP model to blank slate\n" );
    vsp::VSPRenew();
    vsp::ErrorMgr.PopErrorAndPrint( stdout );

    //==== Read Geometry From File ====//
    printf( "Reading model from: %s\n", fname.c_str() );
    vsp::ReadVSPFile( fname );
    vsp::ErrorMgr.PopErrorAndPrint( stdout );

    //==== List out all geoms ====//
    printf( "All geoms in Vehicle:\n" );
    vector<string> geoms = vsp::FindGeoms();
    for ( int i = 0; i < ( int ) geoms.size(); i++ )
    {
        printf( "Geom id: %s name: %s \n", geoms[i].c_str(), vsp::GetGeomName( geoms[i] ).c_str() );
    }
    vsp::ErrorMgr.PopErrorAndPrint( stdout );

    // Final check for errors
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "\n" );
}

void APITestSuite::TestFEAMesh()
{
    printf( "APITestSuite::TestFEAMesh()\n" );

    // Make sure setup works
    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Add Pod Geometry ====//
    printf( "\tAdding Geometry and Creating FeaStructure\n" );
    string pod_id = vsp::AddGeom( "POD" );
    TEST_ASSERT( pod_id.c_str() != nullptr );

    double length = 15.0;

    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "X_Rel_Location", "XForm", 5.0 ), 5.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "X_Rel_Rotation", "XForm", 90 ), 90, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmValUpdate( pod_id, "Length", "Design", length ), length, TEST_TOL );

    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Set Structure Units ====//
    string veh_id = vsp::FindContainer( "Vehicle", 0 );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( veh_id, "StructUnit", "FeaStructure" ), vsp::BFT_UNIT ), vsp::BFT_UNIT, TEST_TOL );

    //==== Add FeaStructure to Pod ====//
    int struct_ind = vsp::AddFeaStruct( pod_id );
    TEST_ASSERT( struct_ind != -1 );

    //==== Create FeaMaterial ====//
    string mat_id = vsp::AddFeaMaterial();
    TEST_ASSERT( mat_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( mat_id, "MassDensity", "FeaMaterial" ), 0.016 ), 0.016, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( mat_id, "ElasticModulus", "FeaMaterial" ), 2.0e6 ), 2.0e6, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( mat_id, "PoissonRatio", "FeaMaterial" ), 0.4 ), 0.4, TEST_TOL );

    //==== Create FeaProperty ====//
    string prop_id = vsp::AddFeaProperty();
    TEST_ASSERT( prop_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( prop_id, "FeaMaterialIndex", "FeaProperty" ), 4 ), 4, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( prop_id, "Thickness", "FeaProperty" ), 0.01 ), 0.01, TEST_TOL );

    //==== Adjust FeaMeshSettings ====//
    vsp::SetFeaMeshVal( pod_id, struct_ind, vsp::CFD_MAX_EDGE_LEN, 0.75 );
    vsp::SetFeaMeshVal( pod_id, struct_ind, vsp::CFD_MIN_EDGE_LEN, 0.2 );

    //==== Add Floor ====//
    string floor_id = vsp::AddFeaPart( pod_id, struct_ind, vsp::FEA_SLICE );
    TEST_ASSERT( floor_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( floor_id, "IncludedElements", "FeaPart" ), vsp::FEA_PART_ELEMENT_TYPE::FEA_SHELL_AND_BEAM ), vsp::FEA_PART_ELEMENT_TYPE::FEA_SHELL_AND_BEAM, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( floor_id, "RelCenterLocation", "FeaPart" ), 0.34 ), 0.34, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( floor_id, "OrientationPlane", "FeaSlice" ), vsp::FEA_SLICE_TYPE::XZ_BODY ), vsp::FEA_SLICE_TYPE::XZ_BODY, TEST_TOL ); // XZ_BODY

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( floor_id, "FeaPropertyIndex", "FeaPart" ), 2 ), 2, TEST_TOL );

    //==== Add Bulkead ====//
    string bulkhead_id = vsp::AddFeaPart( pod_id, struct_ind, vsp::FEA_SLICE );
    TEST_ASSERT( bulkhead_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( bulkhead_id, "IncludedElements", "FeaPart" ), vsp::FEA_PART_ELEMENT_TYPE::FEA_SHELL_AND_BEAM ), vsp::FEA_PART_ELEMENT_TYPE::FEA_SHELL_AND_BEAM, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( bulkhead_id, "RelCenterLocation", "FeaPart" ), 0.15 ), 0.15, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( bulkhead_id, "OrientationPlane", "FeaSlice" ), vsp::FEA_SLICE_TYPE::SPINE_NORMAL ), vsp::FEA_SLICE_TYPE::SPINE_NORMAL, TEST_TOL );

    //==== Add Dome ====//
    string dome_id = vsp::AddFeaPart( pod_id, struct_ind, vsp::FEA_DOME );
    TEST_ASSERT( dome_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( dome_id, "IncludedElements", "FeaPart" ), vsp::FEA_PART_ELEMENT_TYPE::FEA_SHELL ), vsp::FEA_PART_ELEMENT_TYPE::FEA_SHELL, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( dome_id, "X_Location", "FeaDome" ), 0.7 * length ), 0.7 * length, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( dome_id, "A_Radius", "FeaDome" ), 1.5 ), 1.5, TEST_TOL );

    //==== Add Stiffener ====//
    string stiffener_id = vsp::AddFeaPart( pod_id, struct_ind, vsp::FEA_SLICE );
    TEST_ASSERT( stiffener_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( stiffener_id, "IncludedElements", "FeaPart" ), vsp::FEA_PART_ELEMENT_TYPE::FEA_BEAM ), vsp::FEA_PART_ELEMENT_TYPE::FEA_BEAM, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( stiffener_id, "RelCenterLocation", "FeaPart" ), 0.45 ), 0.45, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( stiffener_id, "OrientationPlane", "FeaSlice" ), vsp::FEA_SLICE_TYPE::SPINE_NORMAL ), vsp::FEA_SLICE_TYPE::SPINE_NORMAL, TEST_TOL );

    //==== Add LineArray ====//
    string line_array_id = vsp::AddFeaSubSurf( pod_id, struct_ind, vsp::SS_LINE_ARRAY );
    TEST_ASSERT( line_array_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( line_array_id, "ConstLineType", "SS_LineArray" ), 1 ), 1, TEST_TOL ); // Constant W
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( line_array_id, "Spacing", "SS_LineArray" ), 0.25 ), 0.25, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( line_array_id, "StartLocation", "SS_LineArray" ), 0.125 ), 0.125, TEST_TOL );

    //==== Add Hole ====//
    string hole_id = vsp::AddFeaSubSurf( pod_id, struct_ind, vsp::SS_RECTANGLE );
    TEST_ASSERT( hole_id.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( hole_id, "IncludedElements", "SubSurface" ), vsp::FEA_PART_ELEMENT_TYPE::FEA_BEAM ), vsp::FEA_PART_ELEMENT_TYPE::FEA_BEAM, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( hole_id, "Center_U", "SS_Rectangle" ), 0.65 ), 0.65, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( hole_id, "Center_W", "SS_Rectangle" ), 0.5 ), 0.5, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( hole_id, "U_Length", "SS_Rectangle" ), 0.1 ), 0.1, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( hole_id, "W_Length", "SS_Rectangle" ), 0.1 ), 0.1, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( hole_id, "Test_Type", "SS_Rectangle" ), vsp::INSIDE ), vsp::INSIDE, TEST_TOL );

    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE

    //==== Save Vehicle to File ====//
    string fname = "apitest_FEAMesh.vsp3";
    vsp::WriteVSPFile( fname );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    string print_str = "\tVehicle Saved to " + fname + " \n";
    printf( "%s", print_str.c_str() );

    //=== Set Export File Name ===//
    string export_name = "apitest_FEAMesh_calculix.dat";
    vsp::SetFeaMeshFileName( pod_id, struct_ind, vsp::FEA_CALCULIX_FILE_NAME, export_name );
    print_str = "\tExport File Name Set to " + export_name + " \n";
    printf( "%s", print_str.c_str() );

    //==== Generate FEA Mesh and Export ====//
    printf( "\tGenerating FEA Mesh\n" );
    vsp::ComputeFeaMesh( pod_id, struct_ind, vsp::FEA_CALCULIX_FILE_NAME );

    // Final check for errors
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );    //PopErrorAndPrint returns TRUE if there is an error we want ASSERT to check that this is FALSE
    printf( "\n" );

    printf( "COMPLETE\n" );
}

void APITestSuite::TestEditXSec()
{
    printf( "APITestSuite::TestEditXSec()\n" );

    // Make sure setup works
    vsp::VSPCheckSetup();
    vsp::VSPRenew();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    // Add Stack
    string sid = vsp::AddGeom( "STACK", "" );
    TEST_ASSERT( sid.c_str() != nullptr );

    TEST_ASSERT_DELTA( vsp::SetParmVal( sid, "Tess_W", "Shape", 41 ), 41, TEST_TOL );

    // Get First (and Only) XSec Surf
    string xsec_surf = vsp::GetXSecSurf( sid, 0 );
    TEST_ASSERT( xsec_surf.c_str() != nullptr );

    // Set XSec 1 & 2 to Edit Curve type
    vsp::ChangeXSecShape( xsec_surf, 1, vsp::XS_EDIT_CURVE );
    vsp::ChangeXSecShape( xsec_surf, 2, vsp::XS_EDIT_CURVE );

    // Force Surface Update
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    // Identify XSec 1
    string xsec_1 = vsp::GetXSec( xsec_surf, 1 );
    TEST_ASSERT( xsec_1.c_str() != nullptr );

    // Set XSec 1 to Cubic Bezier (default)
    vsp::EditXSecConvertTo( xsec_1, vsp::CEDIT );

    // Get the control points for the default shape
    vector < vec3d > xsec1_pts = vsp::GetEditXSecCtrlVec( xsec_1, true ); // The returned control points will not be scaled by width and height

    // Identify a control point that lies on the curve and shift it in X and Y
    int move_pnt_ind = 3;
    vec3d new_pnt = vec3d( 2 * xsec1_pts[move_pnt_ind].x(), 2 * xsec1_pts[move_pnt_ind].y(), 0.0 );

    // Move the control point
    vsp::MoveEditXSecPnt( xsec_1, move_pnt_ind, new_pnt );

    // Copy XSec To Clipboard
    vsp::CopyXSec( sid, 1 );
    // Paste To XSec 3
    vsp::PasteXSec( sid, 3 );

    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    // Identify XSec 2
    string xsec_2 = vsp::GetXSec( xsec_surf, 2 );
    TEST_ASSERT( xsec_2.c_str() != nullptr );

    // Turn off R/L symmetry
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::GetXSecParm( xsec_2, "SymType" ), vsp::SYM_NONE ), vsp::SYM_NONE, TEST_TOL ); // TODO: Use enum

    // Set XSec 2 to linear
    vsp::EditXSecConvertTo( xsec_2, vsp::LINEAR );

    // Define a square 
    vector < vec3d > xsec2_pts( 5 );
    xsec2_pts[0] = vec3d( 1.5, 1.5, 0.0 );
    xsec2_pts[1] = vec3d( 1.5, -1.5, 0.0 );
    xsec2_pts[2] = vec3d( -1.5, -1.5, 0.0 );
    xsec2_pts[3] = vec3d( -1.5, 1.5, 0.0 );
    xsec2_pts[4] = vec3d( 1.5, 1.5, 0.0 );

    // u vec must start at 0.0 and end at 1.0
    vector < double > u_vec( 5 );
    u_vec[0] = 0.0;
    u_vec[1] = 0.25;
    u_vec[2] = 0.5;
    u_vec[3] = 0.75;
    u_vec[4] = 1.0;

    vector < double > r_vec( 5 );
    r_vec[0] = 0.0;
    r_vec[1] = 0.0;
    r_vec[2] = 0.0;
    r_vec[3] = 0.0;
    r_vec[4] = 0.0;

    vsp::SetEditXSecPnts( xsec_2, u_vec, xsec2_pts, r_vec );  // Note: points are unscaled by the width and height parms

    vsp::SetXSecWidthHeight( xsec_2, 1.5, 1.5 );

    // Split the square halfway along one edge
    int new_pnt_ind = vsp::EditXSecSplit01( xsec_2, 0.375 );

    // Identify the new control point and shift in Y
    xsec2_pts = vsp::GetEditXSecCtrlVec( xsec_2, true ); // The returned control points will not be scaled by width and height
    new_pnt = vec3d( xsec2_pts[new_pnt_ind].x(), xsec2_pts[new_pnt_ind].y() - 1.0, 0.0 );
    vsp::MoveEditXSecPnt( xsec_2, new_pnt_ind, new_pnt );
    
    // Reset T parameter values to align with previous and next XSec
    xsec2_pts = vsp::GetEditXSecCtrlVec( xsec_2, true ); // The returned control points will not be scaled by width and height
    u_vec.resize( 6 );
    u_vec[0] = 0.0;
    u_vec[1] = 0.125;
    u_vec[2] = 0.25;
    u_vec[3] = 0.375;
    u_vec[4] = 0.5;
    u_vec[5] = 1.0;

    r_vec.resize( 6 );
    r_vec[0] = 0.0;
    r_vec[1] = 0.0;
    r_vec[2] = 0.0;
    r_vec[3] = 0.0;
    r_vec[4] = 0.0;
    r_vec[5] = 0.0;

    vsp::SetEditXSecPnts( xsec_2, u_vec, xsec2_pts, r_vec );

    // Change Positions of XSecs
    TEST_ASSERT_DELTA( vsp::SetParmVal( sid, "XDelta", "XSec_1", 0.0 ), 0.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( sid, "XDelta", "XSec_2", 2.5 ), 2.5, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( sid, "XDelta", "XSec_3", 2.5 ), 2.5, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( sid, "XDelta", "XSec_4", 0.0 ), 0.0, TEST_TOL );

    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    // Flatten ends
    int num_xsecs = vsp::GetNumXSec( xsec_surf );
    for ( int i = 0; i < num_xsecs; i++ )
    {
        string xsec = vsp::GetXSec( xsec_surf, i );
        TEST_ASSERT( xsec.c_str() != nullptr );
        vsp::SetXSecTanAngles( xsec, vsp::XSEC_BOTH_SIDES, 0, -1.0e12, -1.0e12, -1.0e12 );       // Set Tangent Angles At Cross Section
        vsp::SetXSecTanStrengths( xsec, vsp::XSEC_BOTH_SIDES, 0, -1.0e12, -1.0e12, -1.0e12 );  // Set Tangent Strengths At Cross Section
    }

    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    // Final check for errors
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
    printf( "\n" );

    printf( "COMPLETE\n" );
}

// The NASTRAN cards named card, each as its fields, with continuation lines joined on.
static vector < vector < string > > ReadNastranCards( const string &fname, const string &card )
{
    vector < vector < string > > cards;
    FILE *fp = fopen( fname.c_str(), "r" );
    if ( !fp )
    {
        return cards;
    }

    char buf[1024];
    bool in_card = false;
    while ( fgets( buf, sizeof( buf ), fp ) )
    {
        vector < string > fields;
        string field;
        for ( const char *c = buf; *c; c++ )
        {
            if ( *c == ',' || *c == '\n' )
            {
                fields.push_back( field );
                field.clear();
            }
            else if ( *c != ' ' )
            {
                field += *c;
            }
        }

        if ( fields.size() > 1 && fields[0].empty() )
        {
            if ( in_card )
            {
                cards.back().resize( 9 );
                cards.back().insert( cards.back().end(), fields.begin() + 1, fields.end() );
            }
            continue;
        }

        in_card = !fields.empty() && fields[0] == card;
        if ( in_card )
        {
            cards.push_back( fields );
        }
    }
    fclose( fp );
    return cards;
}

// A laminate shell is written to NASTRAN with membrane, bending, shear and coupling materials of its own.
void APITestSuite::TestFEABushProperty()
{
    printf( "APITestSuite::TestFEABushProperty()\n" );

    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    string pod_id = vsp::AddGeom( "POD" );
    int struct_ind = vsp::AddFeaStruct( pod_id );
    vsp::Update();

    string bush_id = vsp::AddFeaProperty( vsp::FEA_BUSH );
    TEST_ASSERT_DELTA( vsp::GetParmVal( vsp::FindParm( bush_id, "FeaPropertyType", "FeaProperty" ) ), vsp::FEA_BUSH, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::GetParmVal( vsp::FindParm( bush_id, "BushK1", "FeaProperty" ) ), 9.0e6, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( bush_id, "BushK4", "FeaProperty" ), 250.0 ), 250.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( bush_id, "BushB2", "FeaProperty" ), 0.5 ), 0.5, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( bush_id, "BushGE6", "FeaProperty" ), 0.02 ), 0.02, TEST_TOL );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    // A bush property can't be a part's shell or cap property.
    string part_id = vsp::GetFeaPartIDVec( vsp::GetFeaStructID( pod_id, struct_ind ) )[0];
    string shell_id = vsp::GetFeaPartPropertyID( part_id );
    vsp::SetFeaPartPropertyID( part_id, bush_id );
    TEST_ASSERT( vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
    TEST_ASSERT( vsp::GetFeaPartPropertyID( part_id ) == shell_id );

    // Part element types that aren't property types still give a beam property, as before.
    string beam_id = vsp::AddFeaProperty( vsp::FEA_SHELL_AND_BEAM );
    TEST_ASSERT_DELTA( vsp::GetParmVal( vsp::FindParm( beam_id, "FeaPropertyType", "FeaProperty" ) ), vsp::FEA_BEAM, TEST_TOL );

    // The bush values survive a save and load.
    vsp::WriteVSPFile( "apitest_FEABush.vsp3" );
    vsp::VSPRenew();
    vsp::ReadVSPFile( "apitest_FEABush.vsp3" );
    TEST_ASSERT_DELTA( vsp::GetParmVal( vsp::FindParm( bush_id, "FeaPropertyType", "FeaProperty" ) ), vsp::FEA_BUSH, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::GetParmVal( vsp::FindParm( bush_id, "BushK4", "FeaProperty" ) ), 250.0, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::GetParmVal( vsp::FindParm( bush_id, "BushB2", "FeaProperty" ) ), 0.5, TEST_TOL );
    TEST_ASSERT_DELTA( vsp::GetParmVal( vsp::FindParm( bush_id, "BushGE6", "FeaProperty" ) ), 0.02, TEST_TOL );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
}

void APITestSuite::TestFEALaminateExport()
{
    printf( "APITestSuite::TestFEALaminateExport()\n" );

    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    string pod_id = vsp::AddGeom( "POD" );
    int struct_ind = vsp::AddFeaStruct( pod_id );
    string veh_id = vsp::FindContainer( "Vehicle", 0 );
    vsp::SetParmVal( vsp::FindParm( veh_id, "StructUnit", "FeaStructure" ), vsp::BIN_UNIT );
    string omit_id = vsp::FindParm( veh_id, "LaminateOmitMID4", "FeaStructure" );
    TEST_ASSERT( !omit_id.empty() );
    TEST_ASSERT_DELTA( vsp::GetParmVal( omit_id ), 0.0, TEST_TOL );

    string face_id = vsp::AddFeaMaterial();
    vsp::SetParmVal( vsp::FindParm( face_id, "FeaMaterialType", "FeaMaterial" ), vsp::FEA_ISOTROPIC );
    vsp::SetParmVal( vsp::FindParm( face_id, "ModulusUnit", "FeaMaterial" ), vsp::PRES_UNIT_PSI );
    vsp::SetParmVal( vsp::FindParm( face_id, "ElasticModulus", "FeaMaterial" ), 1.0e7 );
    vsp::SetParmVal( vsp::FindParm( face_id, "PoissonRatio", "FeaMaterial" ), 0.33 );

    string core_id = vsp::AddFeaMaterial();
    vsp::SetParmVal( vsp::FindParm( core_id, "FeaMaterialType", "FeaMaterial" ), vsp::FEA_ENG_ORTHO );
    vsp::SetParmVal( vsp::FindParm( core_id, "ModulusUnit", "FeaMaterial" ), vsp::PRES_UNIT_PSI );
    const char *names[] = { "E1", "E2", "E3", "nu12", "nu13", "nu23", "G12", "G13", "G23" };
    const double vals[] = { 100, 100, 100, 0.1, 0.1, 0.1, 100, 21000, 11000 };
    for ( int i = 0; i < 9; i++ )
    {
        TEST_ASSERT_DELTA( vsp::SetParmVal( vsp::FindParm( core_id, names[i], "FeaMaterial" ), vals[i] ), vals[i], TEST_TOL );
    }

    string lam_id = vsp::AddFeaMaterial();
    vsp::SetParmVal( vsp::FindParm( lam_id, "FeaMaterialType", "FeaMaterial" ), vsp::FEA_LAMINATE );
    vsp::SetParmVal( vsp::FindParm( lam_id, "LengthUnit", "FeaMaterial" ), vsp::LEN_IN );
    vsp::Update();
    while ( vsp::NumFeaLayers( lam_id ) < 3 )
    {
        vsp::AddFeaLayer( lam_id );
    }
    const double thick[] = { 0.1, 1.0, 0.039 };
    for ( int i = 0; i < 3; i++ )
    {
        string lay_id = vsp::GetFeaLayerIDVec( lam_id )[i];
        vsp::SetFeaLayerMaterialID( lay_id, i == 1 ? core_id : face_id );
        vsp::SetParmVal( vsp::FindParm( lay_id, "Thickness", "FeaLayer" ), thick[i] );
    }

    string prop_id = vsp::AddFeaProperty();
    vsp::SetFeaPropertyMaterialID( prop_id, lam_id );
    for ( const string &part_id : vsp::GetFeaPartIDVec( vsp::GetFeaStructID( pod_id, struct_ind ) ) )
    {
        vsp::SetFeaPartPropertyID( part_id, prop_id );
    }
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    vsp::SetFeaMeshVal( pod_id, struct_ind, vsp::CFD_MAX_EDGE_LEN, 1.0 );
    vsp::SetFeaMeshVal( pod_id, struct_ind, vsp::CFD_MIN_EDGE_LEN, 0.5 );
    vsp::SetFeaMeshFileName( pod_id, struct_ind, vsp::FEA_NASTRAN_FILE_NAME, "apitest_FEALaminate.dat" );

    for ( int omit = 0; omit < 2; omit++ )
    {
        vsp::SetParmVal( omit_id, omit );
        vsp::Update();
        vsp::ComputeFeaMesh( pod_id, struct_ind, vsp::FEA_NASTRAN_FILE_NAME );
        TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

        // Properties and materials are written ahead of the mesh, in the .bdf file.
        auto pshell = ReadNastranCards( "apitest_FEALaminate.bdf", "PSHELL" );
        auto mat2 = ReadNastranCards( "apitest_FEALaminate.bdf", "MAT2" );
        auto mat8 = ReadNastranCards( "apitest_FEALaminate.bdf", "MAT8" );
        TEST_ASSERT( pshell.size() == 1 );
        TEST_ASSERT( mat2.size() == ( omit ? 2 : 3 ) );
        TEST_ASSERT( mat8.size() == 1 );
        if ( pshell.size() != 1 || mat2.size() != ( omit ? 2 : 3 ) || mat8.size() != 1 || pshell[0].size() < 12 )
        {
            continue;
        }

        const vector < string > &ps = pshell[0];
        TEST_ASSERT_DELTA( atof( ps[3].c_str() ), 1.139, 1e-6 );
        TEST_ASSERT_DELTA( atof( ps[5].c_str() ), 1.0, 1e-12 );
        TEST_ASSERT_DELTA( atof( ps[7].c_str() ), 1.0, 1e-12 );
        TEST_ASSERT_DELTA( atof( ps[9].c_str() ), -0.5695, 1e-5 );
        TEST_ASSERT_DELTA( atof( ps[10].c_str() ), 0.5695, 1e-5 );
        TEST_ASSERT( ps[2] == mat2[0][1] );
        TEST_ASSERT( ps[4] == mat2[1][1] );
        TEST_ASSERT( ps[6] == mat8[0][1] );
        TEST_ASSERT( ps[2] != ps[4] && ps[4] != ps[6] && ps[2] != ps[6] );
        TEST_ASSERT( ps[11] == ( omit ? string() : mat2[2][1] ) );

        TEST_ASSERT_DELTA( atof( mat2[0][2].c_str() ), 1369597, 2 );
        TEST_ASSERT_DELTA( atof( mat2[1][2].c_str() ), omit ? 2932957 : 3542820, 2 );
        TEST_ASSERT_DELTA( atof( mat8[0][6].c_str() ), 21199, 1 );
        TEST_ASSERT_DELTA( atof( mat8[0][7].c_str() ), 11106, 1 );
        if ( !omit )
        {
            TEST_ASSERT_DELTA( atof( mat2[2][2].c_str() ), 263829, 1 );
        }
    }

    vsp::SetParmVal( omit_id, 0 );
}

static string AddTestFixPoint( const string &struct_id, double u, double w )
{
    string fp = vsp::AddFeaPartByID( struct_id, vsp::FEA_FIX_POINT );
    vsp::SetParmVal( vsp::FindParm( fp, "PosU", "FeaFixPoint" ), u );
    vsp::SetParmVal( vsp::FindParm( fp, "PosW", "FeaFixPoint" ), w );
    return fp;
}

static string AddTestConnection( const string &assy, const string &a, const string &sa, const string &b, const string &sb, int type )
{
    string c = vsp::AddFeaAssemblyConnection( assy, a, sa, 0, b, sb, 0 );
    vsp::SetParmVal( vsp::FindParm( c, "ConnType", "Connection" ), type );
    vsp::SetParmVal( vsp::FindParm( c, "ConMode", "Connection" ), vsp::FEA_BCM_PIN );
    return c;
}

static int CountLinesStartingWith( const string &fname, const string &start )
{
    int n = 0;
    std::ifstream in( fname.c_str() );
    string line;
    while ( std::getline( in, line ) )
    {
        if ( line.compare( 0, start.size(), start ) == 0 )
        {
            n++;
        }
    }
    return n;
}

void APITestSuite::TestFEAConnectionTypes()
{
    printf( "APITestSuite::TestFEAConnectionTypes()\n" );

    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    string pod_id = vsp::AddGeom( "POD" );
    string sa = vsp::AddFeaStructure( pod_id );
    string sb = vsp::AddFeaStructure( pod_id );
    string assy = vsp::AddFeaAssembly();
    vsp::AddFeaStructureToAssembly( assy, sa );
    vsp::AddFeaStructureToAssembly( assy, sb );

    string a1 = AddTestFixPoint( sa, 0.5, 0.25 ), b1 = AddTestFixPoint( sb, 0.5, 0.25 );
    string a2 = AddTestFixPoint( sa, 0.3, 0.25 ), b2 = AddTestFixPoint( sb, 0.35, 0.25 );
    string aoff = AddTestFixPoint( sa, 0.5, 0.5 );
    vsp::SetParmVal( vsp::FindParm( aoff, "FixedPointType", "FeaFixPoint" ), vsp::FEA_FIX_PT_DELTA_UVN );
    vsp::SetParmVal( vsp::FindParm( aoff, "DeltaN", "FeaFixPoint" ), 1.0 );
    string b3 = AddTestFixPoint( sb, 0.45, 0.5 ), b4 = AddTestFixPoint( sb, 0.55, 0.5 );
    string a3 = AddTestFixPoint( sa, 0.7, 0.75 ), b5 = AddTestFixPoint( sb, 0.65, 0.7 );
    string b6 = AddTestFixPoint( sb, 0.75, 0.7 ), b7 = AddTestFixPoint( sb, 0.7, 0.8 );
    string a4 = AddTestFixPoint( sa, 0.2, 0.6 ), a5 = AddTestFixPoint( sa, 0.8, 0.4 );

    // Both ends on the body: two bush nodes, an RBE3 on each side and a CBUSH.
    AddTestConnection( assy, a1, sa, b1, sb, vsp::FEA_CONN_RBE3_CBUSH_RBE3 );
    // A CBUSH between two points apart, oriented by a vector across it.
    AddTestConnection( assy, a2, sa, b2, sb, vsp::FEA_CONN_CBUSH );
    // Two connections to one off-body point share one RBE3, with no CBUSH.
    AddTestConnection( assy, aoff, sa, b3, sb, vsp::FEA_CONN_RBE3_CBUSH_RBE3 );
    AddTestConnection( assy, aoff, sa, b4, sb, vsp::FEA_CONN_RBE3_CBUSH_RBE3 );
    // Manual RBE3 on three points.
    string c5 = AddTestConnection( assy, a3, sa, b5, sb, vsp::FEA_CONN_MANUAL );
    vsp::AddFeaConnectionManualPoint( c5, b6, sb, 0 );
    vsp::AddFeaConnectionManualPoint( c5, b7, sb, 0 );
    // Manual RBE2s: the second makes b1 a dependent twice, so it is refused.
    string c6 = AddTestConnection( assy, a4, sa, b1, sb, vsp::FEA_CONN_MANUAL );
    vsp::SetParmVal( vsp::FindParm( c6, "ManualElem", "Connection" ), vsp::FEA_MANUAL_RBE2 );
    string c7 = AddTestConnection( assy, a5, sa, b1, sb, vsp::FEA_CONN_MANUAL );
    vsp::SetParmVal( vsp::FindParm( c7, "ManualElem", "Connection" ), vsp::FEA_MANUAL_RBE2 );
    vsp::Update();
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    for ( int i = 0; i < 2; i++ )
    {
        vsp::SetParmVal( vsp::FindParm( i == 0 ? sa : sb, "LegacySpiderBlocks", "StructSettings" ), 0 );
        vsp::SetFeaMeshVal( pod_id, i, vsp::CFD_MAX_EDGE_LEN, 0.5 );
        vsp::SetFeaMeshVal( pod_id, i, vsp::CFD_MIN_EDGE_LEN, 0.25 );
    }
    vsp::SetFeaAssemblyFileName( assy, vsp::FEA_NASTRAN_FILE_NAME, "apitest_FEAConnections.dat" );
    vsp::SetFeaAssemblyFileName( assy, vsp::FEA_CALCULIX_FILE_NAME, "apitest_FEAConnections.inp" );
    vsp::ComputeFeaAssemblyMesh( assy );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    const string bdf = "apitest_FEAConnections.bdf";
    TEST_ASSERT_EQUALS( CountLinesStartingWith( bdf, "RBE3" ), 4 );
    TEST_ASSERT_EQUALS( CountLinesStartingWith( bdf, "CBUSH" ), 2 );
    TEST_ASSERT_EQUALS( CountLinesStartingWith( bdf, "RBE2" ), 1 );
    TEST_ASSERT_EQUALS( CountLinesStartingWith( bdf, "$   merged into RBE3" ), 1 );
    TEST_ASSERT_EQUALS( CountLinesStartingWith( bdf, "$   Error: manual RBE2" ), 1 );

    auto pbush = ReadNastranCards( bdf, "PBUSH" );
    auto cbush = ReadNastranCards( bdf, "CBUSH" );
    TEST_ASSERT_EQUALS( (int)pbush.size(), 1 );
    TEST_ASSERT_EQUALS( (int)cbush.size(), 2 );
    if ( pbush.size() == 1 && cbush.size() == 2 && cbush[0].size() >= 9 && cbush[1].size() >= 8 )
    {
        TEST_ASSERT( pbush[0][2] == "K" );
        TEST_ASSERT( cbush[0][2] == pbush[0][1] );
        // Coincident bush nodes: global axes.  Apart: an orientation vector, no CID.
        TEST_ASSERT( cbush[0][8] == "0" );
        TEST_ASSERT( !cbush[1][5].empty() );
    }

    // Every gridpoint a connection names is written, and written once.
    std::map < string, int > grids;
    for ( const auto &g : ReadNastranCards( bdf, "GRID" ) )
    {
        grids[ g[1] ]++;
    }
    bool once = true;
    for ( const auto &g : grids )
    {
        once = once && g.second == 1;
    }
    TEST_ASSERT( once );

    bool all_found = true;
    for ( const string &card : { string( "RBE3" ), string( "CBUSH" ), string( "RBE2" ) } )
    {
        for ( const auto &c : ReadNastranCards( bdf, card ) )
        {
            vector < int > fields;
            int first = card == "RBE3" ? 7 : ( card == "RBE2" ? 4 : 5 );
            fields.push_back( card == "RBE3" ? 3 : ( card == "RBE2" ? 2 : 3 ) );
            if ( card == "CBUSH" )
            {
                fields.push_back( 4 );
            }
            else
            {
                for ( int f = first; f < (int)c.size(); f++ )
                {
                    fields.push_back( f );
                }
            }
            for ( int f : fields )
            {
                if ( f < (int)c.size() && !c[f].empty() && !grids.count( c[f] ) )
                {
                    all_found = false;
                }
            }
        }
    }
    TEST_ASSERT( all_found );

    // CalculiX: springs for the bush stiffnesses (six for the zero-length bush, three translations for the one
    // between shell nodes, whose rotations CalculiX can't reach), equations for the rest.
    const string inp = "apitest_FEAConnections.inp";
    TEST_ASSERT_EQUALS( CountLinesStartingWith( inp, "*ELEMENT, TYPE=SPRING2" ), 9 );
    TEST_ASSERT_EQUALS( CountLinesStartingWith( inp, "**   CalculiX: CBUSH" ), 1 );
    TEST_ASSERT( CountLinesStartingWith( inp, "*EQUATION" ) >= 24 );
}

// Count the shell elements written under each "$ <name> <struct> shell" header.
static std::map < string, int > CountShellsByBlock( const string &fname )
{
    std::map < string, int > n;
    std::ifstream in( fname.c_str() );
    string line, block;
    while ( std::getline( in, line ) )
    {
        if ( line.compare( 0, 2, "$ " ) == 0 && line.size() > 6 && line.compare( line.size() - 6, 6, " shell" ) == 0 )
        {
            std::istringstream ss( line.substr( 2 ) );
            ss >> block;
        }
        else if ( line.compare( 0, 5, "CQUAD" ) == 0 || line.compare( 0, 5, "CTRIA" ) == 0 )
        {
            n[ block ]++;
        }
    }
    return n;
}

void APITestSuite::TestFEALocalHardpoint()
{
    printf( "APITestSuite::TestFEALocalHardpoint()\n" );

    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    string pod_id = vsp::AddGeom( "POD" );
    string struct_id = vsp::AddFeaStructure( pod_id );
    vsp::AddFeaPartByID( struct_id, vsp::FEA_SLICE );

    string fp1 = AddTestFixPoint( struct_id, 0.5, 0.0 );     // On the slice's joint with the skin.
    string fp2 = AddTestFixPoint( struct_id, 0.53, 0.0 );    // Overlaps the first.
    string fp3 = AddTestFixPoint( struct_id, 0.3, 0.25 );
    string foff = AddTestFixPoint( struct_id, 0.7, 0.5 );
    vsp::SetParmVal( vsp::FindParm( foff, "FixedPointType", "FeaFixPoint" ), vsp::FEA_FIX_PT_DELTA_UVN );
    vsp::SetParmVal( vsp::FindParm( foff, "DeltaN", "FeaFixPoint" ), 1.0 );

    string doubler = vsp::AddFeaProperty( vsp::FEA_SHELL );
    vsp::SetParmVal( vsp::FindParm( doubler, "Thickness", "FeaProperty" ), 0.25 );

    // A bush property is refused.
    string bush = vsp::AddFeaProperty( vsp::FEA_BUSH );
    vsp::SetFeaFixPointHardpointPropertyID( fp1, bush );
    TEST_ASSERT( vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
    TEST_ASSERT( vsp::GetFeaFixPointHardpointPropertyID( fp1 ).empty() );

    for ( const string &fp : { fp1, fp2, fp3, foff } )
    {
        vsp::SetParmVal( vsp::FindParm( fp, "HardptFlag", "FeaFixPoint" ), 1 );
        vsp::SetFeaFixPointHardpointPropertyID( fp, doubler );
        TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
    }
    TEST_ASSERT( vsp::GetFeaFixPointHardpointPropertyID( fp1 ) == doubler );
    vsp::SetParmVal( vsp::FindParm( fp1, "HardptRings", "FeaFixPoint" ), 2 );
    vsp::SetParmVal( vsp::FindParm( fp2, "HardptRings", "FeaFixPoint" ), 2 );
    vsp::SetParmVal( vsp::FindParm( fp3, "HardptSizeMode", "FeaFixPoint" ), vsp::FEA_HARDPT_RADIUS );
    vsp::SetParmVal( vsp::FindParm( fp3, "HardptRadius", "FeaFixPoint" ), 0.6 );
    vsp::Update();

    vsp::SetParmVal( vsp::FindParm( struct_id, "LegacySpiderBlocks", "StructSettings" ), 0 );
    vsp::SetFeaMeshVal( pod_id, 0, vsp::CFD_MAX_EDGE_LEN, 0.5 );
    vsp::SetFeaMeshVal( pod_id, 0, vsp::CFD_MIN_EDGE_LEN, 0.25 );
    vsp::SetFeaMeshFileName( pod_id, 0, vsp::FEA_NASTRAN_FILE_NAME, "apitest_FEAHardpoint.dat" );
    vsp::ComputeFeaMesh( pod_id, 0, vsp::FEA_NASTRAN_FILE_NAME );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    std::map < string, int > n = CountShellsByBlock( "apitest_FEAHardpoint.bdf" );
    string names[3] = { vsp::GetFeaPartName( fp1 ), vsp::GetFeaPartName( fp2 ), vsp::GetFeaPartName( fp3 ) };
    for ( int i = 0; i < 3; i++ )
    {
        TEST_ASSERT( n[ names[i] + "_Hardpoint" ] > 0 );
    }
    // The off-body point has no hardpoint.
    TEST_ASSERT( n.count( vsp::GetFeaPartName( foff ) + "_Hardpoint" ) == 0 );
    // The second point loses its overlap with the first.
    TEST_ASSERT( n[ names[1] + "_Hardpoint" ] < n[ names[0] + "_Hardpoint" ] );

    auto pshell = ReadNastranCards( "apitest_FEAHardpoint.bdf", "PSHELL" );
    bool found = false;
    for ( const auto &p : pshell )
    {
        found = found || ( p.size() > 3 && std::abs( atof( p[3].c_str() ) - 0.25 / 12.0 ) < 1e-5 );
    }
    TEST_ASSERT( found );
}

// Beam mid nodes are left out of the NASTRAN deck, so no SPC1 may name one.
void APITestSuite::TestFEABeamMidNodeSPC()
{
    printf( "APITestSuite::TestFEABeamMidNodeSPC()\n" );

    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    string pod_id = vsp::AddGeom( "POD" );
    string struct_id = vsp::AddFeaStructure( pod_id );
    string slice_id = vsp::AddFeaPartByID( struct_id, vsp::FEA_SLICE );
    // A beam-only part on second order elements: its beams' mid nodes belong to no shell.
    vsp::SetParmVal( vsp::FindParm( slice_id, "CreateBeamElements", "FeaPart" ), 1 );
    vsp::SetParmVal( vsp::FindParm( slice_id, "MarkDelShellElements", "FeaPart" ), vsp::FEA_DELETE );
    vsp::SetParmVal( vsp::FindParm( struct_id, "HighOrderElementFlag", "Global" ), 1 );

    // And a poly beam, whose mid nodes are on no shell either.
    string fpa = AddTestFixPoint( struct_id, 0.3, 0.0 );
    string fpb = AddTestFixPoint( struct_id, 0.7, 0.5 );
    // Off the body, so the point's GRID is on no element and still needs its SPC1.
    vsp::SetParmVal( vsp::FindParm( fpb, "FixedPointType", "FeaFixPoint" ), vsp::FEA_FIX_PT_DELTA_UVN );
    vsp::SetParmVal( vsp::FindParm( fpb, "DeltaN", "FeaFixPoint" ), 1.0 );
    string pbeam = vsp::AddFeaPartByID( struct_id, vsp::FEA_POLY_BEAM );
    vsp::AppendFeaPolyBeamPt( pbeam, fpa, 0 );
    vsp::AppendFeaPolyBeamPt( pbeam, fpb, 0 );

    // Every node of the structure, mid nodes too.
    string bc_id = vsp::AddFeaBC( struct_id, vsp::FEA_BC_STRUCTURE );
    vsp::SetParmVal( vsp::FindParm( bc_id, "ConMode", "FeaBC" ), vsp::FEA_BCM_ALL );
    vsp::Update();

    vsp::SetFeaMeshVal( pod_id, 0, vsp::CFD_MAX_EDGE_LEN, 0.5 );
    vsp::SetFeaMeshVal( pod_id, 0, vsp::CFD_MIN_EDGE_LEN, 0.25 );
    vsp::SetFeaMeshFileName( pod_id, 0, vsp::FEA_NASTRAN_FILE_NAME, "apitest_FEABeamSPC.dat" );
    vsp::ComputeFeaMesh( pod_id, 0, vsp::FEA_NASTRAN_FILE_NAME );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    std::set < string > grids;
    for ( const auto &g : ReadNastranCards( "apitest_FEABeamSPC.bdf", "GRID" ) )
    {
        if ( g.size() > 1 )
        {
            grids.insert( g[1] );
        }
    }
    auto spc = ReadNastranCards( "apitest_FEABeamSPC.bdf", "SPC1" );
    TEST_ASSERT( !grids.empty() );
    TEST_ASSERT( !spc.empty() );

    int missing = 0;
    for ( const auto &c : spc )
    {
        for ( size_t i = 3; i < c.size(); i++ )
        {
            if ( !c[i].empty() && grids.count( c[i] ) == 0 )
            {
                missing++;
            }
        }
    }
    TEST_ASSERT( missing == 0 );
    // Every GRID is constrained, once.
    TEST_ASSERT( spc.size() == grids.size() );
}

// Load attachment rules: one RBE3 from each load point to the nodes of its properties within a slab.
void APITestSuite::TestFEALoadAttach()
{
    printf( "APITestSuite::TestFEALoadAttach()\n" );

    vsp::VSPCheckSetup();
    vsp::VSPRenew();

    string pod_id = vsp::AddGeom( "POD" );
    string struct_id = vsp::AddFeaStructure( pod_id );
    string slice_prop = vsp::AddFeaProperty( vsp::FEA_SHELL );
    for ( int i = 0; i < 3; i++ )
    {
        string s = vsp::AddFeaPartByID( struct_id, vsp::FEA_SLICE );
        vsp::SetParmVal( vsp::FindParm( s, "RelCenterLocation", "FeaPart" ), 0.3 + 0.2 * i );
        vsp::SetFeaPartPropertyID( s, slice_prop );
    }

    // Three load points off the body, one by each slice, and one more by nothing.
    vector < string > pts;
    for ( int i = 0; i < 4; i++ )
    {
        string f = vsp::AddFeaPartByID( struct_id, vsp::FEA_FIX_POINT );
        vsp::SetFeaPartName( f, i < 3 ? "Wing_0_S000" + std::to_string( i + 1 ) : "Tail_S0001" );
        vsp::SetParmVal( vsp::FindParm( f, "FixedPointType", "FeaFixPoint" ), vsp::FEA_FIX_PT_GLOBAL_XYZ );
        vsp::SetParmVal( vsp::FindParm( f, "AbsX", "FeaFixPoint" ), i < 3 ? 3.0 + 2.0 * i : 9.0 );
        pts.push_back( f );
    }
    vsp::Update();

    vsp::SetParmVal( vsp::FindParm( struct_id, "LegacySpiderBlocks", "StructSettings" ), 0 );
    vsp::SetFeaMeshVal( pod_id, 0, vsp::CFD_MAX_EDGE_LEN, 0.4 );
    vsp::SetFeaMeshVal( pod_id, 0, vsp::CFD_MIN_EDGE_LEN, 0.2 );

    string assy = vsp::AddFeaAssembly();
    vsp::AddFeaStructureToAssembly( assy, struct_id );

    string la = vsp::AddFeaLoadAttach( assy );
    vsp::SetFeaLoadAttachNameFilter( la, "wing_*" );     // Case is ignored.
    vsp::SetFeaLoadAttachPropertyIDVec( la, { slice_prop } );
    vsp::SetParmVal( vsp::FindParm( la, "Region", "LoadAttach" ), vsp::FEA_LOAD_SLAB_X );
    vsp::SetParmVal( vsp::FindParm( la, "Tol", "LoadAttach" ), 0.3 );

    // A bush property is refused.
    vsp::SetFeaLoadAttachPropertyIDVec( la, { vsp::AddFeaProperty( vsp::FEA_BUSH ) } );
    TEST_ASSERT( vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
    TEST_ASSERT( vsp::GetFeaLoadAttachPropertyIDVec( la ).size() == 1 );

    // A second rule that repeats the first point loses it; the off point finds nothing.
    string la2 = vsp::AddFeaLoadAttach( assy );
    vsp::AddFeaLoadAttachPoint( la2, pts[0], struct_id, 0 );
    vsp::AddFeaLoadAttachPoint( la2, pts[3], struct_id, 0 );
    vsp::AddFeaLoadAttachPoint( la2, pts[3], struct_id, 0 );
    TEST_ASSERT( vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
    TEST_ASSERT( vsp::NumFeaLoadAttachPoints( la2 ) == 2 );
    vsp::SetFeaLoadAttachPropertyIDVec( la2, { slice_prop } );
    vsp::SetParmVal( vsp::FindParm( la2, "Region", "LoadAttach" ), vsp::FEA_LOAD_SPHERE );
    TEST_ASSERT( vsp::GetFeaLoadAttachIDVec( assy ).size() == 2 );

    vsp::SetFeaAssemblyFileName( assy, vsp::FEA_NASTRAN_FILE_NAME, "apitest_FEALoadAttach.dat" );
    vsp::SetFeaAssemblyFileName( assy, vsp::FEA_CALCULIX_FILE_NAME, "apitest_FEALoadAttach.inp" );
    vsp::ComputeFeaAssemblyMesh( assy );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    auto rbe3 = ReadNastranCards( "apitest_FEALoadAttach.bdf", "RBE3" );
    TEST_ASSERT( rbe3.size() == 3 );
    for ( const auto &c : rbe3 )
    {
        TEST_ASSERT( c.size() > 8 && c[4] == "123456" && c[6] == "123" );
    }
    TEST_ASSERT( CountLinesStartingWith( "apitest_FEALoadAttach.bdf", "$ Load attachment" ) == 2 );
    TEST_ASSERT( CountLinesStartingWith( "apitest_FEALoadAttach.bdf", "$   Warning: load attachment" ) == 2 );
    TEST_ASSERT( CountLinesStartingWith( "apitest_FEALoadAttach.inp", "** LOAD ATTACHMENT" ) == 2 );

    // Translations only, and at most 5 nodes each.
    vsp::SetParmVal( vsp::FindParm( la, "RefC", "LoadAttach" ), vsp::FEA_LOAD_REFC_123 );
    vsp::SetParmVal( vsp::FindParm( la, "MaxNodes", "LoadAttach" ), 5 );
    vsp::ComputeFeaAssemblyMesh( assy );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );
    rbe3 = ReadNastranCards( "apitest_FEALoadAttach.bdf", "RBE3" );
    TEST_ASSERT( rbe3.size() == 3 );
    for ( const auto &c : rbe3 )
    {
        TEST_ASSERT( c.size() == 12 && c[4] == "123" );
    }

    // Saved and read back.
    vsp::WriteVSPFile( "apitest_FEALoadAttach.vsp3", vsp::SET_ALL );
    vsp::VSPRenew();
    vsp::ReadVSPFile( "apitest_FEALoadAttach.vsp3" );
    vector < string > assys = vsp::GetFeaAssemblyIDVec();
    TEST_ASSERT( assys.size() == 1 );
    if ( assys.size() == 1 )
    {
        vector < string > las = vsp::GetFeaLoadAttachIDVec( assys[0] );
        TEST_ASSERT( las.size() == 2 );
        if ( las.size() == 2 )
        {
            TEST_ASSERT( vsp::GetFeaLoadAttachNameFilter( las[0] ) == "wing_*" );
            TEST_ASSERT( vsp::GetFeaLoadAttachPropertyIDVec( las[0] ).size() == 1 );
            TEST_ASSERT( vsp::NumFeaLoadAttachPoints( las[1] ) == 2 );
            TEST_ASSERT( vsp::GetParmVal( vsp::FindParm( las[0], "MaxNodes", "LoadAttach" ) ) == 5 );
            vsp::DeleteFeaLoadAttach( assys[0], las[1] );
            TEST_ASSERT( vsp::GetFeaLoadAttachIDVec( assys[0] ).size() == 1 );
        }
    }

    // Generated points: one per U division of a wing, split at its control surface's edges, on both halves.
    vsp::VSPRenew();
    string wing_id = vsp::AddGeom( "WING" );
    vsp::SetParmVal( wing_id, "SectTess_U", "XSec_1", 6 );        // 5 strips a side.
    string cs = vsp::AddSubSurf( wing_id, vsp::SS_CONTROL );
    vsp::SetParmVal( cs, "UStart", "SS_Control", 0.45 );            // Both edges inside strips: 7 a side.
    vsp::SetParmVal( cs, "UEnd", "SS_Control", 0.65 );
    vsp::Update();
    string wstruct = vsp::AddFeaStructure( wing_id );
    string spar_prop = vsp::AddFeaProperty( vsp::FEA_SHELL );
    for ( double loc : { 0.25, 0.7 } )
    {
        string sp = vsp::AddFeaPartByID( wstruct, vsp::FEA_SPAR );
        vsp::SetParmVal( vsp::FindParm( sp, "RelCenterLocation", "FeaPart" ), loc );
        vsp::SetFeaPartPropertyID( sp, spar_prop );
    }
    vsp::SetParmVal( vsp::FindParm( wstruct, "LegacySpiderBlocks", "StructSettings" ), 0 );
    vsp::SetFeaMeshVal( wing_id, 0, vsp::CFD_MAX_EDGE_LEN, 0.5 );
    vsp::SetFeaMeshVal( wing_id, 0, vsp::CFD_MIN_EDGE_LEN, 0.2 );

    string wassy = vsp::AddFeaAssembly();
    vsp::AddFeaStructureToAssembly( wassy, wstruct );
    string gla = vsp::AddFeaLoadAttach( wassy );
    vsp::SetFeaLoadAttachGenGeomID( gla, wing_id );
    vsp::SetFeaLoadAttachGenPrefix( gla, "Wing_0" );
    vsp::SetParmVal( vsp::FindParm( gla, "GenPoints", "LoadAttach" ), 1 );
    vsp::SetParmVal( vsp::FindParm( gla, "AutoTol", "LoadAttach" ), 1 );
    vsp::SetFeaLoadAttachPropertyIDVec( gla, { spar_prop } );
    vsp::SetFeaAssemblyFileName( wassy, vsp::FEA_NASTRAN_FILE_NAME, "apitest_FEALoadAttachGen.dat" );
    vsp::ComputeFeaAssemblyMesh( wassy );
    TEST_ASSERT( !vsp::ErrorMgr.PopErrorAndPrint( stdout ) );

    rbe3 = ReadNastranCards( "apitest_FEALoadAttachGen.bdf", "RBE3" );
    TEST_ASSERT( rbe3.size() == 14 );
    TEST_ASSERT( CountLinesStartingWith( "apitest_FEALoadAttachGen.bdf", "$   Wing_0_S0007_YDUP = GRID" ) == 1 );
    TEST_ASSERT( CountLinesStartingWith( "apitest_FEALoadAttachGen.bdf", "$   Wing_0_S0008" ) == 0 );
}
