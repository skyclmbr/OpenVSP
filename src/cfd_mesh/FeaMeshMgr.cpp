//
// This file is released under the terms of the NASA Open Source Agreement (NOSA)
// version 1.3 as detailed in the LICENSE file which accompanies this software.
//

// FeaMeshMgr.cpp
//
//////////////////////////////////////////////////////////////////////

#include "FeaMeshMgr.h"
#include <algorithm>
#include "SubSurfaceMgr.h"
#include "StructureMgr.h"
#include "main.h"
#include "StringUtil.h"
#include "MeshAnalysis.h"
#include "StlHelper.h"
#include "MessageMgr.h"
#include "VspUtil.h"
#include "ResultsMgr.h"
#include "SubSurface.h"
#include "Vehicle.h"

#include <map>
#include <set>

//=============================================================//
//=============================================================//

FeaCount::FeaCount()
{
    m_NumNodes = 0;
    m_NumEls = 0;
    m_NumTris = 0;
    m_NumQuads = 0;
    m_NumBeams = 0;
}

//=============================================================//
//=============================================================//

FeaMeshMgrSingleton::FeaMeshMgrSingleton() : CfdMeshMgrSingleton()
{
    m_FeaMeshInProgress = false;
    m_CADOnlyFlag = false;

    m_MessageName = "FEAMessage";

    m_IntersectStructID = string();
    m_IntersectComplete = false;

    m_FeaStructID = string();
    m_ActiveMesh = nullptr;
}

FeaMeshMgrSingleton::~FeaMeshMgrSingleton()
{
    CleanMeshMap();

    CleanUp();
}

// Cleanup done between mesh generation runs.
void FeaMeshMgrSingleton::UpdateStructure()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );
    if ( fea_struct )
    {
        fea_struct->Update();
    }
}

void FeaMeshMgrSingleton::CleanUp()
{
    CfdMeshMgrSingleton::CleanUp();

    m_SimplePropertyVec.clear();
    m_SimpleMaterialVec.clear();
    m_PolyBeamElemVec.clear();

    m_IntersectComplete = false;
}

void FeaMeshMgrSingleton::RenewMesh()
{
    CleanUp();
    CleanMeshMap();
}

// Cleanup done on file-load.
void FeaMeshMgrSingleton::CleanMeshMap()
{
    meshmaptype::iterator it = m_MeshPtrMap.begin();

    while ( it != m_MeshPtrMap.end() )
    {
        if ( m_ActiveMesh == it->second )
        {
            m_ActiveMesh = nullptr;
        }
        delete it->second;
        it++;
    }
    m_MeshPtrMap.clear();
}

void FeaMeshMgrSingleton::SetActiveMesh( const string &struct_id )
{
    meshmaptype::iterator it = m_MeshPtrMap.find( struct_id );

    if ( it == m_MeshPtrMap.end() )
    {
        FeaMesh * fm = new FeaMesh( struct_id );
        m_MeshPtrMap[ struct_id ] = fm;
    }

    m_ActiveMesh = m_MeshPtrMap[ struct_id ];
}

FeaMesh* FeaMeshMgrSingleton::GetMeshPtr( const string &struct_id )
{
    meshmaptype::iterator it = m_MeshPtrMap.find( struct_id );

    if ( it == m_MeshPtrMap.end() )
    {
        return nullptr;
    }
    return m_MeshPtrMap[ struct_id ];
}

bool FeaMeshMgrSingleton::LoadSurfaces()
{
    CleanUp();

    // Clean the active Mesh - leave others un-touched.
    if ( GetMeshPtr() )
    {
        GetMeshPtr()->Cleanup();
    }

    // Identify the structure to mesh (m_FeaMeshStructIndex must be set) 
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( !fea_struct )
    {
        addOutputText( "FeaMesh Failed: Invalid FeaStructure Selection\n" );
        m_FeaMeshInProgress = false;
        return false;
    }

    // Save structure name
    GetMeshPtr()->m_StructName = fea_struct->GetName();

    // Identify number of FeaParts
    GetMeshPtr()->m_NumFeaParts = fea_struct->NumFeaParts();

    // Identify number of FeaFixPoints
    GetMeshPtr()->m_NumFeaFixPoints = fea_struct->GetNumFeaFixPoints();

    LoadSkins();

    return true;
}

void FeaMeshMgrSingleton::LoadSkins()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        FeaPart* prt = fea_struct->GetFeaSkin();

        if ( prt )
        {
            FeaSkin* skin = dynamic_cast<FeaSkin*>( prt );
            assert( skin );

            // Suppression list is built in un-scaled dimensions, but m_MinLen is in scaled dimensions.
            // Use m_MinLen / 10 as tolerance for co-planar test for suppression of U/W feature lines.
            double tol = GetMeshPtr()->m_FeaGridDensity.m_MinLen / GetMeshPtr()->m_LenScale / 10.0;
            fea_struct->BuildSuppressList( tol );

            //===== Add FeaSkins ====//
            vector< XferSurf > skinxfersurfs;

            int skin_index = fea_struct->GetFeaPartIndex( prt );

            // Feature lines that lie on planar FEA parts are suppressed so they are not
            // re-split (the part already cuts there). If a planar part sits near the skin
            // (e.g. an XY tray floor close to the lower surface), over-suppression can
            // leave only degenerate patches and FetchXFerSurf returns nothing — which
            // aborts meshing with "No Surfaces". Retry with full feature splits.
            skin->FetchFeaXFerSurf( skinxfersurfs, 0, fea_struct->GetUSuppress(), fea_struct->GetWSuppress(),
                                    GetSettingsPtr()->m_SplitJoinSurfsFlag );
            if ( skinxfersurfs.empty() &&
                 ( !fea_struct->GetUSuppress().empty() || !fea_struct->GetWSuppress().empty() ) )
            {
                addOutputText( "Warning: suppressed skin feature splits produced no valid patches; retrying without suppressions\n" );
                vector < double > nosuppress;
                skin->FetchFeaXFerSurf( skinxfersurfs, 0, nosuppress, nosuppress,
                                        GetSettingsPtr()->m_SplitJoinSurfsFlag );
            }

            // Load Skin XFerSurf to m_SurfVec
            LoadSurfs( skinxfersurfs, GetMeshPtr()->m_LenScale );

            // begin should be zero here, but we copy the logic from AddStructureSurfParts for readability.
            int begin = m_SurfVec.size() - skinxfersurfs.size();
            int end = m_SurfVec.size();

            for ( int j = begin; j < end; j++ )
            {
                m_SurfVec[j]->SetFeaPartIndex( skin_index );

                if ( skin->m_RemoveSkinFlag() )
                {
                    m_SurfVec[j]->SetIgnoreSurfFlag( true );
                }

                if ( skin->m_CapUMinSuccess &&
                     skin->m_RemoveRootCapFlag() &&
                     m_SurfVec[j]->GetSurfCore()->GetMinU() < 1.0 )
                {
                    m_SurfVec[j]->SetIgnoreSurfFlag( true );
                }

                if ( skin->m_CapUMaxSuccess &&
                     skin->m_RemoveTipCapFlag() &&
                     m_SurfVec[j]->GetSurfCore()->GetMaxU() > ( skin->m_UMax - 1.0 ) )
                {
                    m_SurfVec[j]->SetIgnoreSurfFlag( true );
                }
            }

        }
    }
}

void FeaMeshMgrSingleton::TransferMeshSettings()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        GetMeshPtr()->m_StructSettings = SimpleFeaMeshSettings();
        GetMeshPtr()->m_StructSettings.CopyFrom( fea_struct->GetStructSettingsPtr() );

        GetMeshPtr()->m_FeaGridDensity = SimpleFeaGridDensity();
        GetMeshPtr()->m_FeaGridDensity.CopyFrom( fea_struct->GetFeaGridDensityPtr() );

        if ( GetMeshPtr()->m_StructSettings.m_ConvertToQuadsFlag )
        {
            // Increase target edge length because tris are split into quads.
            // A tri with edge length 1.0 will result in an average quad edge of 0.349
            GetMeshPtr()->m_FeaGridDensity.ScaleMesh( 2.536 );
        }
    }

    GetMeshPtr()->m_LenScale = m_Vehicle->ComputeStructuresScaleFactor();

    char buf[255];
    snprintf( buf, sizeof( buf ), "Scaling lengths by %f\n", GetMeshPtr()->m_LenScale );
    addOutputText( buf );
}

void FeaMeshMgrSingleton::IdentifyCompIDNames()
{
    m_CompIDNameMap.clear();

    if ( !GetMeshPtr() )
    {
        return;
    }

    for ( size_t i = 0; i < m_SurfVec.size(); i++ )
    {
        if ( m_CompIDNameMap.count( m_SurfVec[i]->GetFeaPartIndex() ) == 0 )
        {
            m_CompIDNameMap[m_SurfVec[i]->GetFeaPartIndex()] = GetMeshPtr()->m_StructName + "_" + GetMeshPtr()->m_FeaPartNameVec[m_SurfVec[i]->GetFeaPartIndex()];
        }
    }
}

void FeaMeshMgrSingleton::GetMassUnit()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    switch ( m_Vehicle->m_StructUnit() )
    {
        case vsp::SI_UNIT:
            GetMeshPtr()->m_MassUnit = "kg";
            break;

        case vsp::CGS_UNIT:
            GetMeshPtr()->m_MassUnit = "g";
            break;

        case vsp::MPA_UNIT:
            GetMeshPtr()->m_MassUnit = "tonne"; // or Mg/
            break;

        case vsp::BFT_UNIT:
            GetMeshPtr()->m_MassUnit = "slug";
            break;

        case vsp::BIN_UNIT:
            GetMeshPtr()->m_MassUnit = "lbf*sec" + string( 1, (char) 178 ) + "/in";
            break;
    }
}

void FeaMeshMgrSingleton::TransferFeaData()
{

    vector < string > prop_id_vec( m_SimplePropertyVec.size() );
    for ( int i = 0; i < m_SimplePropertyVec.size(); i++ )
    {
        prop_id_vec[i] = m_SimplePropertyVec[i].m_ID;
    }

    // Transfer FeaPart Data
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        vector < FeaPart* > fea_part_vec = fea_struct->GetFeaPartVec();
        GetMeshPtr()->m_FeaPartNameVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartIDVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartTypeVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartNumSurfVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartKeepDelShellElementsVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartCreateBeamElementsVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartPropertyIndexVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartCapPropertyIndexVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartPropertyIDVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartCapPropertyIDVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartNumChainsVec.resize( GetMeshPtr()->m_NumFeaParts );
        GetMeshPtr()->m_FeaPartChainCapPropertyIDVec.assign( GetMeshPtr()->m_NumFeaParts, vector < string > () );
        GetMeshPtr()->m_FeaPartChainCapPropertyIndexVec.assign( GetMeshPtr()->m_NumFeaParts, vector < int > () );

        for ( size_t i = 0; i < fea_part_vec.size(); i++ )
        {
            GetMeshPtr()->m_FeaPartNameVec[i] = fea_part_vec[i]->GetName();
            GetMeshPtr()->m_FeaPartIDVec[i] = fea_part_vec[i]->GetID();
            GetMeshPtr()->m_FeaPartTypeVec[i] = fea_part_vec[i]->GetType();
            GetMeshPtr()->m_FeaPartNumSurfVec[i] = fea_part_vec[i]->NumFeaPartSurfs();
            GetMeshPtr()->m_FeaPartKeepDelShellElementsVec[i] = fea_part_vec[i]->m_KeepDelShellElements();
            GetMeshPtr()->m_FeaPartCreateBeamElementsVec[i] = fea_part_vec[i]->m_CreateBeamElements();
            GetMeshPtr()->m_FeaPartPropertyIndexVec[i] = vector_find_val( prop_id_vec, fea_part_vec[i]->m_FeaPropertyID );
            GetMeshPtr()->m_FeaPartCapPropertyIndexVec[i] = vector_find_val( prop_id_vec, fea_part_vec[i]->m_CapFeaPropertyID );
            GetMeshPtr()->m_FeaPartPropertyIDVec[i] = fea_part_vec[i]->m_FeaPropertyID;
            GetMeshPtr()->m_FeaPartCapPropertyIDVec[i] = fea_part_vec[i]->m_CapFeaPropertyID;
            GetMeshPtr()->m_FeaPartNumChainsVec[i] = 0;

            // A poly beam's chains are its segments, each with its own beam property.
            FeaPolyBeam* pbeam = dynamic_cast < FeaPolyBeam* > ( fea_part_vec[i] );
            if ( pbeam )
            {
                int nseg = pbeam->NumSegments();
                GetMeshPtr()->m_FeaPartNumChainsVec[i] = nseg;
                GetMeshPtr()->m_FeaPartChainCapPropertyIDVec[i].resize( nseg );
                GetMeshPtr()->m_FeaPartChainCapPropertyIndexVec[i].resize( nseg );
                for ( int iseg = 0; iseg < nseg; iseg++ )
                {
                    string pid = pbeam->GetSegment( iseg )->m_FeaPropertyID;
                    GetMeshPtr()->m_FeaPartChainCapPropertyIDVec[i][iseg] = pid;
                    GetMeshPtr()->m_FeaPartChainCapPropertyIndexVec[i][iseg] = vector_find_val( prop_id_vec, pid );
                }
            }
        }
    }
}

void FeaMeshMgrSingleton::TransferPropMatData()
{
    // Transfer FeaMaterial Data
    vector < FeaMaterial* > fea_mat_vec = StructureMgr.GetFeaMaterialVec();
    m_SimpleMaterialVec.resize( fea_mat_vec.size() );
    vector < string > mat_id_vec( fea_mat_vec.size() );

    for ( size_t i = 0; i < fea_mat_vec.size(); i++ )
    {
        fea_mat_vec[i]->Update();
        mat_id_vec[i] = fea_mat_vec[i]->GetID();
    }

    // Laminates take their layers' materials, so copy once all are up to date.
    for ( size_t i = 0; i < fea_mat_vec.size(); i++ )
    {
        m_SimpleMaterialVec[i] = SimpleFeaMaterial();
        m_SimpleMaterialVec[i].CopyFrom( fea_mat_vec[i] );
    }

    Vehicle *veh = VehicleMgr.GetVehicle();
    m_LaminateOmitMID4 = veh && veh->m_LaminateOmitMID4();

    // Transfer FeaProperty Data
    vector < FeaProperty* > fea_prop_vec = StructureMgr.GetFeaPropertyVec();
    m_SimplePropertyVec.resize( fea_prop_vec.size() );

    for ( size_t i = 0; i < fea_prop_vec.size(); i++ )
    {
        fea_prop_vec[i]->Update();
        m_SimplePropertyVec[i] = SimpleFeaProperty();
        m_SimplePropertyVec[i].CopyFrom( fea_prop_vec[i], mat_id_vec );
    }

}

void FeaMeshMgrSingleton::TransferSubSurfData()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    vector < string > prop_id_vec( m_SimplePropertyVec.size() );
    for ( int i = 0; i < m_SimplePropertyVec.size(); i++ )
    {
        prop_id_vec[i] = m_SimplePropertyVec[i].m_ID;
    }

    if ( fea_struct )
    {
        vector < SubSurface* > fea_ss_vec = fea_struct->GetFeaSubSurfVec();
        m_SimpleSubSurfaceVec.resize( fea_ss_vec.size() );

        for ( size_t i = 0; i < fea_ss_vec.size(); i++ )
        {
            m_SimpleSubSurfaceVec[i] = SimpleSubSurface();
            m_SimpleSubSurfaceVec[ i ].CopyFrom( fea_ss_vec[ i ], prop_id_vec );
        }
    }

    if ( GetMeshPtr() )
    {
        // Identify number of FeaSubSurfaces
        GetMeshPtr()->m_NumFeaSubSurfs = m_SimpleSubSurfaceVec.size();
        GetMeshPtr()->m_FeaSubSurfNumChainsVec.resize( GetMeshPtr()->m_NumFeaSubSurfs );
        for ( size_t i = 0; i < GetMeshPtr()->m_NumFeaSubSurfs; i++ )
        {
            GetMeshPtr()->m_FeaSubSurfNumChainsVec[i] = 0;
        }
        // Duplicate subsurface data in mesh data structure so it will be available
        // after mesh generation is complete.
        GetMeshPtr()->m_SimpleSubSurfaceVec = m_SimpleSubSurfaceVec;
    }
}

void FeaMeshMgrSingleton::TransferBCData()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        vector< FeaBC* > bc_vec = fea_struct->GetFeaBCVec();

        int nbc = bc_vec.size();
        GetMeshPtr()->m_BCVec.resize( nbc );

        for ( int i = 0; i < nbc; i++ )
        {
            GetMeshPtr()->m_BCVec[i].CopyFrom( bc_vec[i] );
        }
    }
}

bool FeaMeshMgrSingleton::CheckPropMat( vector < SimpleSubSurface > &ssvec, FeaMesh* mesh )
{
    bool pass = true;

    char buf[512];

    for ( size_t i = 0; i < m_SimplePropertyVec.size(); i++ )
    {
        if ( m_SimplePropertyVec[ i ].GetSimpFeaMatIndex() == -1 )
        {
            snprintf( buf, sizeof( buf ), "Could not find material '%s' '%s'\n", m_SimplePropertyVec[ i ].m_FeaMatID.c_str(), m_SimplePropertyVec[ i ].m_MaterialName.c_str() );
            addOutputText( string( buf ) );
            pass = false;
        }
    }

    for ( size_t i = 0; i < ssvec.size(); i++ )
    {
        if ( ssvec[ i ].m_KeepDelShellElements == vsp::FEA_KEEP )
        {
            if ( ssvec[ i ].GetFeaPropertyIndex() == -1 )
            {
                snprintf( buf, sizeof( buf ), "Could not find subsurface shell property '%s'\n", ssvec[ i ].GetFeaPropertyID().c_str() );
                addOutputText( string( buf ) );
                pass = false;
            }
        }
        if ( ssvec[ i ].m_CreateBeamElements )
        {
            if ( ssvec[ i ].GetCapFeaPropertyIndex() == -1 )
            {
                snprintf( buf, sizeof( buf ), "Could not find subsurface cap property '%s'\n", ssvec[ i ].GetCapFeaPropertyID().c_str() );
                addOutputText( string( buf ) );
                pass = false;
            }
        }
    }

    if ( mesh )
    {
        for ( size_t i = 0; i < mesh->m_FeaPartPropertyIndexVec.size(); i++ )
        {
            if ( mesh->m_FeaPartKeepDelShellElementsVec[i] == vsp::FEA_KEEP )
            {
                if ( mesh->m_FeaPartPropertyIndexVec[ i ] == -1 )
                {
                    snprintf( buf, sizeof( buf ), "Could not find part shell property '%s'\n", mesh->m_FeaPartPropertyIDVec[ i ].c_str() );
                    addOutputText( string( buf ) );
                    pass = false;
                }
            }
        }

        for ( size_t i = 0; i < mesh->m_FeaPartCapPropertyIndexVec.size(); i++ )
        {
            if ( i < mesh->m_FeaPartChainCapPropertyIndexVec.size() && !mesh->m_FeaPartChainCapPropertyIndexVec[i].empty() )
            {
                // Chains with their own properties (poly beam segments) do not use the part's.
                for ( size_t j = 0; j < mesh->m_FeaPartChainCapPropertyIndexVec[i].size(); j++ )
                {
                    if ( mesh->m_FeaPartChainCapPropertyIndexVec[i][j] == -1 )
                    {
                        snprintf( buf, sizeof( buf ), "Could not find beam property '%s' of %s segment %d\n", mesh->m_FeaPartChainCapPropertyIDVec[i][j].c_str(), mesh->m_FeaPartNameVec[i].c_str(), (int)j );
                        addOutputText( string( buf ) );
                        pass = false;
                    }
                }
            }
            else if ( mesh->m_FeaPartCreateBeamElementsVec[i] )
            {
                if ( mesh->m_FeaPartCapPropertyIndexVec[ i ] == -1 )
                {
                    snprintf( buf, sizeof( buf ), "Could not find part cap property '%s'\n", mesh->m_FeaPartCapPropertyIDVec[ i ].c_str() );
                    addOutputText( string( buf ) );
                    pass = false;
                }
            }
        }
    }

    return pass;
}

vector < string > FeaMeshMgrSingleton::GetSimplePropertyIDVec()
{
    vector < string > prop_id_vec( m_SimplePropertyVec.size() );
    for ( int i = 0; i < m_SimplePropertyVec.size(); i++ )
    {
        prop_id_vec[i] = m_SimplePropertyVec[i].m_ID;
    }
    return prop_id_vec;
}

// A mesh written after properties or materials change is written with them as they now are.
bool FeaMeshMgrSingleton::IndexAndCheckPropMat( FeaMesh* mesh )
{
    mesh->IndexFeaProperties( GetSimplePropertyIDVec() );

    if ( !CheckPropMat( mesh->m_SimpleSubSurfaceVec, mesh ) )
    {
        addOutputText( "Material or property not identified.  No mesh files written.\n" );
        return false;
    }
    return true;
}

void FeaMeshMgrSingleton::GenerateFeaMesh()
{
    m_FeaMeshInProgress = true;

#ifdef DEBUG_TIME_OUTPUT
    addOutputText( "Init Timer\n" );
#endif

    // The structure is updated by whoever starts the mesh, on the model's own thread --
    // doing it here raced the screen, which updates the same structure on every refresh.
    addOutputText( "Transfer Mesh Settings\n" );
    TransferMeshSettings();

    LoadSurfaces();

    if ( m_SurfVec.size() == 0 )
    {
        addOutputText( "No Surfaces.  Done.\n" );
        RecordResults();
        m_FeaMeshInProgress = false;
        MessageMgr::getInstance().Send( "ScreenMgr", "UpdateAllScreens" );
        return;
    }

    if ( !m_CADOnlyFlag )
    {
        // Hide all geoms after loading surfaces and settings
        m_Vehicle->HideAll();
    }

    GetMassUnit();

    // Transfer common property and material data to FeaMeshMgr.
    // This is repeated in ExportAssemblyMesh() and ExportFeaMesh().
    // Part-property associations can not change, but material thicknesses and dimensions can.
    // This allows some level of structural redesign without regenerating a mesh.
    TransferPropMatData();

    addOutputText( "Transfer FEA Data\n" );
    TransferFeaData();

    addOutputText( "Transfer Subsurf Data\n" );
    TransferSubSurfData();

    if ( !CheckPropMat( m_SimpleSubSurfaceVec, GetMeshPtr() ) )
    {
        addOutputText( "Material or property not identified.\n" );
        RecordResults();
        m_FeaMeshInProgress = false;
        MessageMgr::getInstance().Send( "ScreenMgr", "UpdateAllScreens" );
        return;
    }

    // Needs to be after TransferSubSurfData so SubSurf BC's can be indexed.
    // Needs to be after TransferFeaData() so FeaParts can be indexed.
    TransferBCData();

    TransferDrawObjData();

    addOutputText( "Merge Co-Planar Parts\n" );
    MergeCoplanarParts();

    AddStructureSurfParts();

    addOutputText( "Clean Merge Surfs\n" );
    CleanMergeSurfs( /* skip_duplicate_removal */ true ); // Must be called before AddStructureFixPoints to prevent FEA Fix Point surface misidentification

    // Must be after CleanMergeSurfs() as that is when m_SurfVec is last updated.
    BuildMeshOrientationLookup();

    addOutputText( "Add Structure Fix Points\n" );
    AddStructureFixPoints();

    addOutputText( "Add Structure Poly Beams\n" );
    AddStructurePolyBeams();

    addOutputText( "Add Structure Trim Planes\n" );
    AddStructureTrimPlanes();

    addOutputText( "Identify CompID Names\n" );
    IdentifyCompIDNames();

    // TODO: Update and Build Domain for Half Mesh?

    addOutputText( "Build Slice Planes\n" );
    BuildGrid();

    // addOutputText( "Intersect\n" ); // Output in intersect() itself.
    Intersect();

    if ( false )
    {
    addOutputText( "Degen Corners\n" );
    FindDegenCorners();

    addOutputText( "Add Degen Corner Chains\n" );
    AddDegenCornerChains();
    }

    RecordIntCurves();

    m_IntersectComplete = true;

    if ( m_CADOnlyFlag )
    {
        m_DrawObjsStale = true;

        addOutputText( "Finished\n" );

        m_FeaMeshInProgress = false;
        m_CADOnlyFlag = false;
        MessageMgr::getInstance().Send( "ScreenMgr", "UpdateAllScreens" );
        return;
    }

    addOutputText( "Build Target Map\n" );
    BuildTargetMap( CfdMeshMgrSingleton::VOCAL_OUTPUT );

    // addOutputText( "InitMesh\n" ); // Output inside InitMesh
    InitMesh();

    addOutputText( "Sub Tag Tris\n" );
    SubTagTris();

    addOutputText( "Set Fixed Points\n" );
    SetFixPointSurfaceNodes();

    Remesh( CfdMeshMgrSingleton::VOCAL_OUTPUT );

    if ( GetMeshPtr() && GetMeshPtr()->m_StructSettings.m_ConvertToQuadsFlag )
    {
        addOutputText( "ConvertToQuads\n" );
        ConvertToQuads();
    }

    ConnectBorderNodes( false );        // No Wakes
    ConnectBorderNodes( true );         // Only Wakes

    PostMesh();

    addOutputText( "Build Single Tag Map\n" );
    SubSurfaceMgr.BuildSingleTagMap();

    addOutputText( "Check Subsurf Border Intersect\n" );
    CheckSubSurfBorderIntersect();

    addOutputText( "Check Duplicate Subsurface Intersects\n" );
    CheckDuplicateSSIntersects();

    addOutputText( "Build Fea Mesh\n" );
    BuildFeaMesh();

    addOutputText( "Remove Subsurf FEA Tris\n" );
    RemoveSubSurfFeaTris();

    addOutputText( "Tag Fea Nodes\n" );
    TagFeaNodes();

    ApplyLocalHardpoints();

    GetMeshPtr()->m_MeshReady = true;

    RecordResults();

    GetMeshPtr()->m_MeshDOUpToDate = false;
    m_DrawObjsStale = true;

    addOutputText( "Finished\n" );

    m_FeaMeshInProgress = false;
    MessageMgr::getInstance().Send( "ScreenMgr", "UpdateAllScreens" );
}

// A structure's mesh is open by design -- a part's edge stops where the part does, and a half
// mesh stops at the symmetry plane -- and every joint between parts puts more than two elements
// on one edge, so the CFD mesher's watertight verdict means nothing here.  What is reported in
// its place is the free edges, those of one shell element alone, which is how a structure's
// connections are checked: a part that should meet another and does not shows up there.
void FeaMeshMgrSingleton::RecordResults()
{
    m_LastResultID = string();

    Results* res = ResultsMgr.CreateResults( "FEAMesh", "FEA mesh generation results." );

    if ( !res )
    {
        return;
    }

    m_LastResultID = res->GetID();

    FeaMesh* mesh = GetMeshPtr();

    int num_nodes = 0;
    int num_els = 0;
    int num_tris = 0;
    int num_quads = 0;
    int num_beams = 0;
    int num_free_edges = 0;

    if ( mesh && mesh->m_MeshReady )
    {
        num_nodes = ( int )mesh->m_NumNodes;
        num_els = ( int )mesh->m_NumEls;
        num_tris = ( int )mesh->m_NumTris;
        num_quads = ( int )mesh->m_NumQuads;
        num_beams = ( int )mesh->m_NumBeams;

        // Each shell element's edges, between corners, by the numbers the nodes are written with.
        vector< pair< long long int, long long int > > edges;

        for ( int i = 0; i < ( int )mesh->m_FeaElementVec.size(); i++ )
        {
            FeaElement* el = mesh->m_FeaElementVec[i];
            int type = el->GetElementType();

            if ( type != FeaElement::FEA_TRI_3 && type != FeaElement::FEA_TRI_6 &&
                 type != FeaElement::FEA_QUAD_4 && type != FeaElement::FEA_QUAD_8 )
            {
                continue;
            }

            int ncorner = ( int )el->m_Corners.size();

            for ( int j = 0; j < ncorner; j++ )
            {
                long long int a = el->m_Corners[j]->m_Index;
                long long int b = el->m_Corners[( j + 1 ) % ncorner]->m_Index;

                if ( a == b )
                {
                    continue;
                }

                if ( a > b )
                {
                    std::swap( a, b );
                }

                edges.push_back( make_pair( a, b ) );
            }
        }

        // An edge listed once is free.
        std::sort( edges.begin(), edges.end() );
        size_t e = 0;
        while ( e < edges.size() )
        {
            size_t f = e + 1;
            while ( f < edges.size() && edges[f] == edges[e] )
            {
                f++;
            }
            if ( f - e == 1 )
            {
                num_free_edges++;
            }
            e = f;
        }
    }

    res->Add( new NameValData( "Num_Nodes", num_nodes, "Number of nodes in the mesh." ) );
    res->Add( new NameValData( "Num_Els", num_els, "Number of elements in the mesh." ) );
    res->Add( new NameValData( "Num_Tris", num_tris, "Number of triangular shell elements." ) );
    res->Add( new NameValData( "Num_Quads", num_quads, "Number of quadrilateral shell elements." ) );
    res->Add( new NameValData( "Num_Beams", num_beams, "Number of beam elements." ) );
    res->Add( new NameValData( "Num_Free_Edges", num_free_edges, "Number of shell element edges with no other shell element on them." ) );
}

void FeaMeshMgrSingleton::ExportFeaMesh( const string &structID )
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( structID );
    FeaMesh* mesh = GetMeshPtr( structID );

    if ( mesh && fea_struct )
    {
        mesh->m_StructSettings.CopyPostOpFrom( fea_struct->GetStructSettingsPtr() );

        TransferPropMatData();

        if ( !IndexAndCheckPropMat( mesh ) )
        {
            return;
        }

        mesh->ExportFeaMesh();
    }
}

void FeaMeshMgrSingleton::ExportCADFiles()
{
    if ( !m_IntersectComplete )
    {
        return;
    }

    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        GetMeshPtr()->m_StructSettings.CopyPostOpFrom( fea_struct->GetStructSettingsPtr());
    }

    if ( GetSettingsPtr()->GetExportFileFlag( vsp::FEA_IGES_FILE_NAME ) || GetSettingsPtr()->GetExportFileFlag( vsp::FEA_STEP_FILE_NAME ) )
    {
        BuildNURBSCurvesVec(); // Note: Must be called before BuildNURBSSurfMap

        BuildNURBSSurfMap();
    }

    string delim = StringUtil::get_delim( GetSettingsPtr()->m_CADLabelDelim );

    // The surfaces were scaled into the structures' analysis unit for meshing.
    WriteNURBSSurfsCAD( GetSettingsPtr()->GetExportFileFlag( vsp::FEA_IGES_FILE_NAME ), GetSettingsPtr()->GetExportFileName( vsp::FEA_IGES_FILE_NAME ),
                        GetSettingsPtr()->GetExportFileFlag( vsp::FEA_STEP_FILE_NAME ), GetSettingsPtr()->GetExportFileName( vsp::FEA_STEP_FILE_NAME ),
                        m_Vehicle->GetStructLenUnit(), GetSettingsPtr()->m_STEPTol, GetSettingsPtr()->m_STEPMergePoints,
                        GetSettingsPtr()->m_CADLabelID, GetSettingsPtr()->m_CADLabelSurfNo, GetSettingsPtr()->m_CADLabelSplitNo,
                        GetSettingsPtr()->m_CADLabelName, delim, GetSettingsPtr()->m_STEPRepresentation );

}

void FeaMeshMgrSingleton::MergeCoplanarParts()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    vector < VspSurf > all_surf_vec;
    vector < vec3d > all_norm_vec;
    vector < int > all_feaprt_ind_vec;
    vector < int > feaprt_surf_ind_vec;

    if ( fea_struct && GetMeshPtr() )
    {
        vector < FeaPart* > fea_part_vec = fea_struct->GetFeaPartVec();

        // Collect all surfaces and compute norms
        for ( size_t k = 0; k < GetMeshPtr()->m_NumFeaParts; k++ )
        {
            if ( fea_part_vec[k]->GetType() != vsp::FEA_DOME && fea_part_vec[k]->GetType() != vsp::FEA_SKIN )
            {
                vector < VspSurf > surf_vec = fea_part_vec[k]->GetFeaPartSurfVec();

                for ( size_t j = 0; j < surf_vec.size(); j++ )
                {
                    all_surf_vec.push_back( surf_vec[j] );
                    all_feaprt_ind_vec.push_back( k );
                    all_norm_vec.push_back( surf_vec[j].CompNorm01( 0.5, 0.5 ) );
                    feaprt_surf_ind_vec.push_back( j );
                }
            }
        }

        for ( size_t i = 0; i < (int)all_norm_vec.size(); i++ )
        {
            for ( size_t j = i + 1; j < (int)all_norm_vec.size(); j++ )
            {
                if ( ( std::abs( std::abs( dot( all_norm_vec[i], all_norm_vec[j] ) ) - 1.0 ) <= FLT_EPSILON ) && ( all_norm_vec[j].mag() >= FLT_EPSILON ) && ( all_norm_vec[i].mag() >= FLT_EPSILON ) )
                {
                    vec3d pntA = all_surf_vec[i].CompPnt01( 0.5, 0.5 );
                    vec3d pntB = all_surf_vec[j].CompPnt01( 0.5, 0.5 );

                    BndBox bboxA, bboxB;
                    all_surf_vec[i].GetBoundingBox( bboxA );
                    all_surf_vec[j].GetBoundingBox( bboxB );

                    // Reverse FEA part expansion
                    BndBox temp_bboxA = bboxA;
                    BndBox temp_bboxB = bboxB;
                    
                    temp_bboxA.Expand( -FEA_PART_EXPANSION_FACTOR );
                    temp_bboxB.Expand( -FEA_PART_EXPANSION_FACTOR );

                    if ( ( dist_pnt_2_plane( pntA, all_norm_vec[i], pntB ) <= FLT_EPSILON ) && Compare( temp_bboxA, temp_bboxB ) )
                    {
                        // Merging L/R (etc.) symmetry copies of a coplanar part (e.g. XY tray floor).
                        // Surf::Intersect only pairs matching FeaSymmIndex when >= 0; keep FeaSymmIndex=-1
                        // so one merged plane still cuts both mirrored skins/webs and remains a single mesh.
                        bool cross_symm = ( all_surf_vec[i].GetFeaSymmIndex() >= 0 &&
                                            all_surf_vec[j].GetFeaSymmIndex() >= 0 &&
                                            all_surf_vec[i].GetFeaSymmIndex() != all_surf_vec[j].GetFeaSymmIndex() );

                        VspSurf new_surf = all_surf_vec[i];
                        if ( cross_symm )
                        {
                            new_surf.SetFeaSymmIndex( -1 );
                        }

                        vec3d maxA = bboxA.GetMax();
                        vec3d maxB = bboxB.GetMax();
                        vec3d minA = bboxA.GetMin();
                        vec3d minB = bboxB.GetMin();

                        if ( ( all_feaprt_ind_vec[i] != all_feaprt_ind_vec[j] ) && dist( maxA, maxB ) <= FLT_EPSILON && dist( minA, minB ) <= FLT_EPSILON )
                        {
                            // Coplanar surfaces are same size and location. One surface kept, other is deleted
                            //  Note: Priority for which FeaPart data is kept is given to earlier index in fea_part_vec

                            // Update Parent Surface for Fixed Points. This is only supported for FeaParts placed in the 
                            //  same location, not for overlaps due to symmetry.
                            for ( size_t k = 0; k < fea_part_vec.size(); k++ )
                            {
                                if ( fea_struct->FeaPartIsFixPoint( k ) )
                                {
                                    FeaFixPoint* fixpnt = dynamic_cast<FeaFixPoint*>( fea_part_vec[k] );
                                    assert( fixpnt );

                                    string oldID = fea_part_vec[all_feaprt_ind_vec[j]]->GetID();
                                    string newID = fea_part_vec[all_feaprt_ind_vec[i]]->GetID();

                                    if ( strcmp( oldID.c_str(), fixpnt->m_ParentFeaPartID.c_str() ) == 0 )
                                    {
                                        fixpnt->m_ParentFeaPartID = newID;
                                    }
                                }
                            }
                        }
                        else 
                        {
                            // Coplanar surfaces are symmetric. Delete one surface resize the other. 
                            // Note: Fixed points on the oversized surface will not be at the same UW coordinate

                            // Identify how much larger to make the new surface (Note: May result in undesired surface intersections)
                            BndBox new_bbox = bboxA;
                            new_bbox.Update( bboxB );
                            double scale_factor = 1 + ( new_bbox.GetLargestDist() - bboxA.GetLargestDist() ) / bboxA.GetLargestDist();

                            // Move center of the surface to the orgin prior to expanding
                            vec3d centerA = ( maxA + minA ) / 2;
                            vec3d new_center = new_bbox.GetCenter();

                            new_surf.Offset( -1 * centerA );
                            new_surf.Scale( scale_factor );
                            new_surf.Offset( new_center );
                            if ( cross_symm )
                            {
                                new_surf.SetFeaSymmIndex( -1 );
                            }
                        }

                        fea_part_vec[all_feaprt_ind_vec[i]]->DeleteFeaPartSurf( feaprt_surf_ind_vec[i] );

                        // Adjust surf indexes for deleted surface
                        for ( size_t n = 0; n < feaprt_surf_ind_vec.size(); n++ )
                        {
                            if ( all_feaprt_ind_vec[i] == all_feaprt_ind_vec[n] && ( feaprt_surf_ind_vec[i] < feaprt_surf_ind_vec[n] ) )
                            {
                                feaprt_surf_ind_vec[n] -= 1;
                            }
                        }

                        fea_part_vec[all_feaprt_ind_vec[j]]->DeleteFeaPartSurf( feaprt_surf_ind_vec[j] );

                        // Adjust surf indexes for deleted surface
                        for ( size_t n = 0; n < feaprt_surf_ind_vec.size(); n++ )
                        {
                            if ( all_feaprt_ind_vec[j] == all_feaprt_ind_vec[n] && ( feaprt_surf_ind_vec[j] < feaprt_surf_ind_vec[n] ) )
                            {
                                feaprt_surf_ind_vec[n] -= 1;
                            }
                        }

                        // Add merged surface
                        fea_part_vec[all_feaprt_ind_vec[i]]->AddFeaPartSurf( new_surf );
                        // Update surface index
                        feaprt_surf_ind_vec[i] = fea_part_vec[all_feaprt_ind_vec[i]]->GetFeaPartSurfVec().size() - 1;
                        all_surf_vec[i] = new_surf;
                        all_surf_vec[j] = new_surf;
                        all_norm_vec[j] = vec3d(); // Only clear normal vector of deleted surface

                        // Output warning if FeaParts are different due to data loss (symmetric parts retain all FeaPart data)
                        if ( all_feaprt_ind_vec[i] != all_feaprt_ind_vec[j] )
                        {
                            string output = "WARNING: Coplanar Surfaces Merged: " + fea_part_vec[all_feaprt_ind_vec[i]]->GetName() +
                                ", " + fea_part_vec[all_feaprt_ind_vec[j]]->GetName() + "\n";

                            addOutputText( output );
                        }
                    }
                }
            }
        }
    }
}

void FeaMeshMgrSingleton::AddStructureSurfParts()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        // Identify the max Surf ID of structure's parent surfaces (not necessarily equal to m_SurfVec.size() due to CleanMergedSurfs)
        int start_surf_id = 0;
        for ( size_t i = 0; i < m_SurfVec.size(); i++ )
        {
            start_surf_id = max( start_surf_id, m_SurfVec[i]->GetSurfID() );
        }
        start_surf_id += 1;

        vector < FeaPart* > fea_part_vec = fea_struct->GetFeaPartVec();

        // One bar for all the parts.
        ProgressStage bar( this, "Structure Parts", ( int )GetMeshPtr()->m_NumFeaParts );

        //===== Add FeaParts ====//
        for ( unsigned int i = 0; i < GetMeshPtr()->m_NumFeaParts; i++ ) // Do Not Assume Skin is Index 0
        {
            bar.Step();

            if ( !fea_struct->FeaPartIsFixPoint( i ) &&
                 !fea_struct->FeaPartIsSkin( i ) &&
                 !fea_struct->FeaPartIsTrim( i ) )
            {
                vector< XferSurf > partxfersurfs;

                fea_part_vec[i]->FetchFeaXFerSurf( partxfersurfs, -9999 + ( i - 1 ), std::vector< double >(),
                                                   std::vector< double >(), GetSettingsPtr()->m_SplitJoinSurfsFlag );

                // Load FeaPart XFerSurf to m_SurfVec
                LoadSurfs( partxfersurfs, GetMeshPtr()->m_LenScale, start_surf_id );
                start_surf_id += partxfersurfs.size();

                // Identify the FeaPart index and add to m_FeaPartSurfVec
                int begin = m_SurfVec.size() - partxfersurfs.size();
                int end = m_SurfVec.size();

                for ( int j = begin; j < end; j++ )
                {
                    m_SurfVec[j]->SetFeaPartIndex( i );
                }
            }
        }
    }
}

// A fix point is given in the parent surface's parameters.  A patch cut from that surface is
// not always a plain piece of it -- a wing's trailing edge patch is the strip at one end of w
// joined to the strip at the other -- so the patch has to be asked where the point falls in
// its own terms.  A point the patch does not cover is handed back unchanged; it was never
// going to be used, and an invented number would be worse than the original.
static vec2d FixPointPatchUW( const Surf *srf, const vec2d &uw )
{
    double u, w;

    if ( srf->ToPatchUW( uw.x(), uw.y(), u, w ) )
    {
        return vec2d( u, w );
    }

    return uw;
}

void FeaMeshMgrSingleton::AddStructureFixPoints()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        vector < FeaPart* > fea_part_vec = fea_struct->GetFeaPartVec();

        //===== Add FeaParts ====//
        for ( unsigned int i = 0; i < fea_struct->NumFeaParts(); i++ ) // Do Not Assume Skin is Index 0
        {
            if ( fea_struct->FeaPartIsFixPoint( i ) )
            {
                //===== Add FixedPoint Data ====//
                FeaFixPoint* fixpnt = dynamic_cast<FeaFixPoint*>( fea_part_vec[i] );
                assert( fixpnt );
                FixPoint fxpt;

                fxpt.m_Pnt = fixpnt->GetPntVec( GetMeshPtr()->m_LenScale );

                int npt = fxpt.m_Pnt.size();

                fxpt.m_FeaPartIndex = i;
                fxpt.m_PtMassFlag = fixpnt->m_FixPointMassFlag.Get();
                if ( fxpt.m_PtMassFlag )
                {
                    fxpt.m_PtMass = fixpnt->m_FixPointMass_FEM.Get();
                }
                else
                {
                    // The flag should ensure this value is ignored, but there is no harm in zeroing
                    // it out just in case.
                    fxpt.m_PtMass = 0.0;
                }

                // Initialize node vector to -1.  Set in TagFeaNodes
                fxpt.m_NodeIndex.resize( npt, -1 );
                fxpt.m_SpiderIndex.resize( npt );

                // A point on a poly beam is not on a surface; it is a node of the beam.
                if ( fixpnt->m_FixedPointType() == vsp::FEA_FIX_PT_ON_BODY && !fixpnt->GetParentPolyBeam() )
                {
                    fxpt.m_FeaParentPartIndex = fea_struct->GetFeaPartIndex( fixpnt->m_ParentFeaPartID );
                    fxpt.m_OnBody = true;
                    vec2d uw = fixpnt->GetUW();
                    fxpt.m_UW = uw;

                    for ( size_t j = 0; j < npt; j++ )
                    {
                        bool onborder = false;
                        int iborder = -1;

                        // Identify the surface index and coordinate points for the fixed point
                        vector < int > surf_index;
                        for ( size_t k = 0; k < m_SurfVec.size(); k++ )
                        {
                            if ( m_SurfVec[k]->GetFeaPartIndex() == fea_struct->GetFeaPartIndex( fixpnt->m_ParentFeaPartID ) &&
                                 m_SurfVec[k]->GetFeaPartSurfNum() == j )
                            {
                                // Surfaces here are patches.  We're detecting points that fall on two patches because the border
                                // values of the parameter are valid on both patches.  This is not true when you reach the max/min
                                // limit of a patch.  I.e. W=0.0 and W=1.0 are the same point, but both do not get added by this
                                // logic.
                                vec2d puw = FixPointPatchUW( m_SurfVec[k], fxpt.m_UW );

                                if ( m_SurfVec[k]->ValidUW( puw, 0.0 ) )
                                {
                                    surf_index.push_back( k );

                                    int border = m_SurfVec[k]->UWPointOnBorder( puw.x(), puw.y(), 1e-6 );
                                    if ( border != SurfCore::NOBNDY )
                                    {
                                        onborder = true;
                                        iborder = border;
                                    }
                                }
                            }
                        }


                        // Identify points on border where uw does not match up.
                        if ( onborder && surf_index.size() == 1 )  // Point is on border, but no second surface identified.
                        {
                            for ( size_t k = 0; k < m_SurfVec.size(); k++ )  // Loop over surface patches again.
                            {
                                // Any copy of the parent part, not only copy j.  A point on a symmetry plane
                                // lies on the border that copy j shares with its mirror image, which has a
                                // different FeaPartSurfNum.  BorderMatch keeps copies that share no border out.
                                if ( m_SurfVec[k]->GetFeaPartIndex() == fea_struct->GetFeaPartIndex( fixpnt->m_ParentFeaPartID ) )
                                {
                                    if ( surf_index[0] != k ) // Skip already identified patch.
                                    {
                                        if ( m_SurfVec[surf_index[0]]->BorderMatch( iborder, m_SurfVec[k] ) )
                                        {
                                            surf_index.push_back( k );
                                        }
                                    }
                                }
                            }
                        }

                        if ( surf_index.empty() )
                        {
                            surf_index.push_back( -1 );
                        }

                        fxpt.m_SurfInd.push_back( surf_index );

                        if ( surf_index.size() > 1 )
                        {
                            fxpt.m_BorderFlag.push_back( BORDER_FIX_POINT );
                        }
                        else
                        {
                            fxpt.m_BorderFlag.push_back( SURFACE_FIX_POINT ); // Possibly re-set in CheckFixPointIntersects()
                        }

                    }
                }
                else
                {
                    fxpt.m_OnBody = false;
                    fxpt.m_FeaParentPartIndex = -1;
                }

                GetMeshPtr()->m_FixPntVec.push_back( fxpt );
            }
        }
    }
}

void FeaMeshMgrSingleton::ForceSurfaceFixPoints( int surf_indx, vector < vec2d > &adduw )
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    for ( size_t n = 0; n < GetMeshPtr()->m_NumFeaFixPoints; n++ )  // Loop over all fix points.
    {
        FixPoint fxpt = GetMeshPtr()->m_FixPntVec[ n ];       // This fix point

        if ( fxpt.m_OnBody )
        {
            for ( size_t j = 0; j < fxpt.m_SurfInd.size(); j++ )  // For all multiplicity of points (symmetry, arrays, etc)
            {
                if ( fxpt.m_SurfInd[j].size() == 1 )      // On one surface only (not a boundary or intersection)
                {
                    if ( fxpt.m_SurfInd[ j ][0] == surf_indx )  // It is _this_ surface
                    {
                        if ( fxpt.m_BorderFlag[ j ] == SURFACE_FIX_POINT )  // Should be redundant by now, but to be safe.
                        {
                            adduw.push_back( FixPointPatchUW( m_SurfVec[ surf_indx ], fxpt.m_UW ) );
                        }
                    }
                }
            }
        }
    }
}

void FeaMeshMgrSingleton::AddStructureTrimPlanes()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        vector < FeaPartTrim * > trims;
        fea_struct->FetchAllTrimPlanes( trims );


        int ntrimpart = trims.size();
        GetMeshPtr()->m_NumFeaTrimParts = ntrimpart;

        int ntrimgroup = 0;
        for ( int i = 0; i < ntrimpart; i++ )
        {
            FeaPartTrim * trim = trims[i];

            if ( trim )
            {
                ntrimgroup += trim->CountTrimPlanes();
            }
        }


        GetMeshPtr()->m_TrimVec.reserve( ntrimgroup );

        for ( int i = 0; i < ntrimpart; i++ )
        {
            FeaPartTrim * trim = trims[i];

            if ( trim )
            {
                vector < vector < vec3d > > pti;
                vector < vector < vec3d > > normi;
                vector < vector < VspSurf > > surfi;

                trim->FetchTrimPlanes( pti, normi, surfi, GetMeshPtr()->m_LenScale );

                int nadd = pti.size();

                for ( int j = 0; j < nadd; j++ )
                {
                    PartTrim t;
                    t.m_TrimPt = pti[j];
                    t.m_TrimNorm = normi[j];
                    t.m_TrimSurf = surfi[j];
                    t.m_TrimSymm = j;

                    GetMeshPtr()->m_TrimVec.push_back( t );
                }
            }
        }
    }
}

void FeaMeshMgrSingleton::BuildMeshOrientationLookup()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    GetMeshPtr()->m_PartSurfOrientation.resize( GetMeshPtr()->m_NumFeaParts );

    //==== FeaProperties ====//
    for ( unsigned int i = 0; i < GetMeshPtr()->m_NumFeaParts; i++ )
    {
        int surf_num = GetMeshPtr()->m_FeaPartNumSurfVec[i];
        GetMeshPtr()->m_PartSurfOrientation[i].resize( surf_num );
        for ( int isurf = 0; isurf < surf_num; isurf++ )
        {
            Surf *srf = GetFeaSurf( i, isurf );  // i is partID, isurf is surf_number
            if ( srf )
            {
                vec3d orient = srf->GetFeaElementOrientation();
                GetMeshPtr()->m_PartSurfOrientation[i][isurf] = orient;
            }
        }
    }
}

void FeaMeshMgrSingleton::RemoveTrimTris()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    double trimtol = 0.01 * GetGridDensityPtr()->m_MinLen;
    if ( GetMeshPtr()->m_TrimVec.size() > 0 ) // Skip if there are no trim groups.
    {
        int nsurf = ( int ) m_SurfVec.size();

        // The trim groups that can cull a point of each surface.  A group made for another
        // symmetry copy culls none of them.
        vector < vector < int > > surf_trims( nsurf );
        for ( int s = 0; s < nsurf; ++s )
        {
            int isymm = m_SurfVec[ s ]->GetFeaSymmIndex();
            for ( int i = 0; i < GetMeshPtr()->m_TrimVec.size(); i++ )
            {
                if ( isymm < 0 || isymm == GetMeshPtr()->m_TrimVec[i].m_TrimSymm )
                {
                    surf_trims[ s ].push_back( i );
                }
            }
        }

        // The center of every face, found side by side, each surface by one thread.
        vector < vector < vec3d > > surf_cp( nsurf );
        RunStage( "Trim Face Centers", nsurf, [&]( int s )
        {
            if ( surf_trims[ s ].empty() )
            {
                return;
            }

            const list < Face * > &faceList = m_SurfVec[ s ]->GetMesh()->GetFaceList();
            surf_cp[ s ].reserve( faceList.size() );
            for ( list < Face * >::const_iterator t = faceList.begin(); t != faceList.end(); ++t )
            {
                surf_cp[ s ].push_back( ( *t )->ComputeCenterPnt( m_SurfVec[ s ] ) );
            }
        } );

        for ( int s = 0; s < nsurf; ++s ) // every surface
        {
            bool delSomeTris = false;

            const list < Face * > &faceList = m_SurfVec[ s ]->GetMesh()->GetFaceList();
            const vector < int > &trims = surf_trims[ s ];
            if ( trims.empty() )
            {
                continue;
            }

            int k = 0;
            for ( list < Face * >::const_iterator t = faceList.begin(); t != faceList.end(); ++t ) // every triangle
            {
                const vec3d &cp = surf_cp[ s ][ k ];
                k++;

                for ( size_t m = 0; m < trims.size(); m++ )
                {
                    // This seems convoluted, but it needs to be cumulative.
                    if ( GetMeshPtr()->m_TrimVec[ trims[m] ].CullPtByTrimGroup( cp, m_SurfVec[s]->GetFeaSymmIndex(), trimtol ) )
                    {
                        ( *t )->deleteFlag = true;
                        delSomeTris = true;
                        break; // Once flagged for deletion, don't check further trim groups, go to next tri.
                    }
                }
            }

            if ( delSomeTris ) // Skip removal if no tris in this m_SurfVec were flagged for deletion.
            {
                m_SurfVec[ s ]->GetMesh()->RemoveInteriorFacesEdgesNodes();
            }
        }
    }
}

void FeaMeshMgrSingleton::CheckDuplicateSSIntersects()
{
    // Check for SubSurface intersection chains that overlap, which are identified by the same end points.
    //  This is done to ensure no duplicate beam elements are created along the intersection curve. At this
    //  time, priority is given to the earlier SubSurface (lower index).

    vector< ISegChain* > chains( m_ISegChainList.begin(), m_ISegChainList.end() );

    // The chains of each tessellation size, in list order.  Only chains of one size can match.
    std::map< size_t, vector< int > > by_size;
    for ( int i = 0; i < (int)chains.size(); i++ )
    {
        by_size[ chains[i]->m_TessVec.size() ].push_back( i );
    }

    for ( int c1_index = 0; c1_index < (int)chains.size(); c1_index++ )
    {
        ISegChain** c1 = &chains[ c1_index ];

        if ( !( *c1 )->m_BorderFlag && ( *c1 )->m_SSIntersectIndex >= 0 )
        {
            const vector< int > &same = by_size[ ( *c1 )->m_TessVec.size() ];
            for ( size_t k = 0; k < same.size(); k++ )
            {
                int c2_index = same[k];
                ISegChain** c2 = &chains[ c2_index ];

                if ( !( *c2 )->m_BorderFlag && ( *c2 )->m_SSIntersectIndex >= 0 && c1_index != c2_index )
                {
                    if ( ( *c1 )->m_TessVec.size() == ( *c2 )->m_TessVec.size() && ( *c1 )->m_SSIntersectIndex != ( *c2 )->m_SSIntersectIndex )
                    {
                        bool match = false;

                        if ( dist( ( *c1 )->m_TessVec[0]->m_Pnt, ( *c2 )->m_TessVec[0]->m_Pnt ) <= FLT_EPSILON
                             && dist( ( *c1 )->m_TessVec.back()->m_Pnt, ( *c2 )->m_TessVec.back()->m_Pnt ) <= FLT_EPSILON )
                        {
                            match = true;
                        }
                        else if ( dist( ( *c1 )->m_TessVec[0]->m_Pnt, ( *c2 )->m_TessVec.back()->m_Pnt ) <= FLT_EPSILON
                                  && dist( ( *c1 )->m_TessVec.back()->m_Pnt, ( *c2 )->m_TessVec[0]->m_Pnt ) <= FLT_EPSILON )
                        {
                            match = true;
                        }

                        if ( match )
                        {
                            if ( ( *c1 )->m_SSIntersectIndex < ( *c2 )->m_SSIntersectIndex ) // Priority given to lower SubSurface index
                            {
                                ( *c2 )->m_BorderFlag = false;
                                ( *c2 )->m_SSIntersectIndex = -1;
                            }
                            else
                            {
                                ( *c1 )->m_BorderFlag = false;
                                ( *c1 )->m_SSIntersectIndex = -1;
                            }
                        }
                    }
                }
            }
        }
    }
}

// The index of the subsurface carrying a mesh tag, or -1 when none does.
static int SimpSubSurfIndexFromTag( const vector < SimpleSubSurface > &ssvec, int tag )
{
    for ( int i = 0; i < (int)ssvec.size(); i++ )
    {
        if ( ssvec[i].m_Tag == tag )
        {
            return i;
        }
    }
    return -1;
}

void FeaMeshMgrSingleton::BuildFeaMesh()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    bool highorder = GetMeshPtr()->m_StructSettings.m_HighOrderElementFlag;
    double trimtol = 0.01 * GetGridDensityPtr()->m_MinLen;

    // Fixed points that no meshed surface holds get a node of their own: off-body points, and
    // on-body points whose parent surfaces are all removed (e.g. a removed skin).  This comes
    // first so a structure with no surface mesh still has its fixed-point nodes.
    AddFreeFixPointNodes();

    // Poly beams do not lie on a surface; their elements are free of the surface mesh, and share
    // nodes with it only where they meet (their end fixed points), which TagFeaNodes merges.
    BuildPolyBeamElements();

    //==== Collect All Nodes and Tris ====//
    vector < vec2d > all_uw_vec;
    vector < int > uw_surf_ind_vec; // Vector of surface index for each UW point
    vector < vec3d > all_pnt_vec;
    vector < SimpFace > all_face_vec;
    vector < int > tri_surf_ind_vec; // Vector of surface index for each SimpTri

    // BuildFeaMesh() is called after ConvertToQuads().  So, we need to skip every other point for a tri
    // mesh, but use every point for a quad mesh.
    int tessIncrement = 2;
    if ( GetMeshPtr()->m_StructSettings.m_ConvertToQuadsFlag )
    {
        tessIncrement = 1;
    }

    // Build FeaBeam Intersections
    list< ISegChain* >::iterator c;

    for ( c = m_ISegChainList.begin(); c != m_ISegChainList.end(); ++c )
    {
        if ( !( *c )->m_BorderFlag ) // Only include intersection curves
        {
            // Check at least one surface intersection cap flag is true
            bool BeamElementsA = GetMeshPtr()->m_FeaPartCreateBeamElementsVec[( *c )->m_SurfA->GetFeaPartIndex()];
            bool BeamElementsB = GetMeshPtr()->m_FeaPartCreateBeamElementsVec[( *c )->m_SurfB->GetFeaPartIndex()];

            vector < vec3d > ipntVec, inormVec;
            vector < vec2d > iuwVec;
            vector < int > ssindexVec;
            Surf* NormSurf = nullptr;
            int FeaPartIndex = -1;

            // Check if one surface is a skin and one is an FeaPart (m_CompID = -9999)
            if ( ( BeamElementsA || BeamElementsB ) &&
                ( ( ( *c )->m_SurfA->GetCompID() < 0 && ( *c )->m_SurfB->GetCompID() >= 0 ) || ( ( *c )->m_SurfB->GetCompID() < 0 && ( *c )->m_SurfA->GetCompID() >= 0 ) ) )
            {
                vec3d center;

                if ( ( *c )->m_SurfA->GetCompID() < 0 && BeamElementsA )
                {
                    FeaPartIndex = ( *c )->m_SurfA->GetFeaPartIndex();
                    center = ( *c )->m_SurfA->GetBBox().GetCenter();
                }
                else if ( ( *c )->m_SurfB->GetCompID() < 0 && BeamElementsB )
                {
                    FeaPartIndex = ( *c )->m_SurfB->GetFeaPartIndex();
                    center = ( *c )->m_SurfB->GetBBox().GetCenter();
                }

                // Identify the normal surface as the skin surface
                if ( ( *c )->m_SurfA->GetCompID() >= 0 )
                {
                    NormSurf = ( *c )->m_SurfA;
                }
                else if ( ( *c )->m_SurfB->GetCompID() >= 0 )
                {
                    NormSurf = ( *c )->m_SurfB;
                }

                // Get points and compute normals
                for ( int j = 0; j < (int)( *c )->m_TessVec.size(); j += tessIncrement )  // Increment by tessIncrement
                {
                    Puw* Puw = ( *c )->m_TessVec[j]->GetPuw( NormSurf );
                    iuwVec.push_back( vec2d( Puw->m_UW[0], Puw->m_UW[1] ) );
                    vec3d norm = NormSurf->GetSurfCore()->CompNorm( Puw->m_UW[0], Puw->m_UW[1] );
                    norm.normalize();

                    if ( NormSurf->GetFlipFlag() )
                    {
                        norm = -1 * norm;
                    }

                    inormVec.push_back( norm );
                    ipntVec.push_back( ( *c )->m_TessVec[j]->m_Pnt );
                    ssindexVec.push_back( -1 ); // Indicates not a subsurface intersection
                }

                // Check if the direction of ipntVec. Reverse point and norm vec order if negative
                double theta = signed_angle( ipntVec[0] - center, ipntVec.back() - center, center );
                if ( theta < 0 )
                {
                    reverse( inormVec.begin(), inormVec.end() );
                    reverse( ipntVec.begin(), ipntVec.end() );
                }
            }
            // Check for an intersection with the same component ID -> indicates a subsurface intersection
            else if ( ( *c )->m_SurfA->GetCompID() == ( *c )->m_SurfB->GetCompID() && ( *c )->m_SurfA->GetCompID() >= 0 )
            {
                if ( ( *c )->m_SSIntersectIndex >= 0 )
                {
                    FeaPartIndex = ( *c )->m_SurfA->GetFeaPartIndex();
                    NormSurf = ( *c )->m_SurfA;

                    // Get points and compute normals
                    for ( int j = 0; j < (int)( *c )->m_TessVec.size(); j += tessIncrement )  // Increment by tessIncrement
                    {
                        Puw* Puw = ( *c )->m_TessVec[j]->GetPuw( NormSurf );
                        iuwVec.push_back( vec2d( Puw->m_UW[0], Puw->m_UW[1] ) );
                        vec3d norm = NormSurf->GetSurfCore()->CompNorm( Puw->m_UW[0], Puw->m_UW[1] );
                        norm.normalize();

                        if ( NormSurf->GetFlipFlag() )
                        {
                            norm = -1 * norm;
                        }

                        inormVec.push_back( norm );
                        ipntVec.push_back( ( *c )->m_TessVec[j]->m_Pnt );
                        ssindexVec.push_back( ( *c )->m_SSIntersectIndex );
                    }
                }
            }

            int ichain = 0;
            if ( FeaPartIndex >= 0 )
            {
                if ( ( *c )->m_SSIntersectIndex >= 0 )
                {
                    ichain = GetMeshPtr()->m_FeaSubSurfNumChainsVec[ ( *c )->m_SSIntersectIndex ];
                    GetMeshPtr()->m_FeaSubSurfNumChainsVec[ ( *c )->m_SSIntersectIndex ]++;
                }
                else
                {
                    ichain = GetMeshPtr()->m_FeaPartNumChainsVec[ FeaPartIndex ];
                    GetMeshPtr()->m_FeaPartNumChainsVec[ FeaPartIndex ]++;
                }
            }

            int normsurfindx = vector_find_val( m_SurfVec, NormSurf );
            // Define FeaBeam elements
            for ( int j = 1; j < (int)ipntVec.size(); j++ )
            {
                vec3d start_pnt = ipntVec[j - 1];
                vec3d end_pnt = ipntVec[j];

                // Check for collapsed beam elements (caused by bug in Intersect where invalid intersection points are added to m_BinMap)
                if ( dist( start_pnt, end_pnt ) < FLT_EPSILON )
                {
                    printf( "Warning: Collapsed Beam Element Skipped\n" );
                    break;
                }

                if ( GetMeshPtr()->m_TrimVec.size() > 0 ) // Skip if there are no trim groups.
                {
                    bool skipElement = false;
                    vec3d mid_pnt = 0.5 * ( start_pnt + end_pnt );

                    for ( int i = 0; i < GetMeshPtr()->m_TrimVec.size(); i++ )
                    {
                        // This seems convoluted, but it needs to be cumulative.
                        if ( GetMeshPtr()->m_TrimVec[i].CullPtByTrimGroup( mid_pnt, NormSurf->GetFeaSymmIndex(), trimtol ) )
                        {
                            skipElement = true;
                            break; // Once flagged for deletion, don't check further trim groups, go to next beam segment.
                        }
                    }

                    if ( skipElement )
                    {
                        break;
                    }
                }

                //// Use node point if close to beam endpoints (avoids tolerance errors in BuildIndMap and FindPntInd)
                //for ( size_t k = 0; k < node_vec.size(); k++ )
                //{
                //    if ( dist( node_vec[k], start_pnt ) <= FLT_EPSILON )
                //    {
                //        start_pnt = node_vec[k];
                //    }
                //    else if ( dist( node_vec[k], end_pnt ) <= FLT_EPSILON )
                //    {
                //        end_pnt = node_vec[k];
                //    }
                //}

                all_pnt_vec.push_back( start_pnt );
                all_pnt_vec.push_back( end_pnt );
                uw_surf_ind_vec.push_back( NormSurf->GetSurfID() );
                uw_surf_ind_vec.push_back( NormSurf->GetSurfID() );
                all_uw_vec.push_back( iuwVec[j - 1] );
                all_uw_vec.push_back( iuwVec[j] );

                FeaBeam* beam = new FeaBeam;
                beam->Create( start_pnt, end_pnt, inormVec[ j - 1 ],  inormVec[ j ] );
                beam->SetFeaPartIndex( FeaPartIndex );
                beam->SetFeaSSIndex( ssindexVec[j] );
                beam->SetFeaPartSurfNum( m_SurfVec[normsurfindx]->GetFeaPartSurfNum() );
                beam->SetChainIndex( ichain );
                GetMeshPtr()->m_FeaElementVec.push_back( beam );
                GetMeshPtr()->m_NumBeams++;
            }
        }
    }

    // Where each surface's faces start in all_face_vec.
    vector < int > face_start( m_SurfVec.size() + 1 );

    for ( int s = 0; s < (int)m_SurfVec.size(); s++ )
    {
        face_start[s] = (int)all_face_vec.size();

        vector < vec2d > uw_vec_curr = m_SurfVec[s]->GetMesh()->GetSimpUWPntVec();
        vector < vec3d > pnt_vec_curr = m_SurfVec[s]->GetMesh()->GetSimpPntVec();
        vector < SimpFace > face_vec_curr = m_SurfVec[ s ]->GetMesh()->GetSimpFaceVec();

        for ( size_t i = 0; i < face_vec_curr.size(); i++ )
        {
            // Offset SimpTri indexes 
            face_vec_curr[i].ind0 += all_pnt_vec.size();
            face_vec_curr[i].ind1 += all_pnt_vec.size();
            face_vec_curr[i].ind2 += all_pnt_vec.size();
            if( face_vec_curr[i].m_isQuad )
            {
                face_vec_curr[i].ind3 += all_pnt_vec.size();
            }

            all_face_vec.push_back( face_vec_curr[i] );
            tri_surf_ind_vec.push_back( s );
        }

        for ( size_t i = 0; i < pnt_vec_curr.size(); i++ )
        {
            all_pnt_vec.push_back( pnt_vec_curr[i] );
            all_uw_vec.push_back( uw_vec_curr[i] );
            uw_surf_ind_vec.push_back( s );
        }
    }
    face_start[ m_SurfVec.size() ] = (int)all_face_vec.size();

    if ( all_pnt_vec.size() == 0 )
    {
        // No surface or beam nodes, e.g. a structure whose skin is removed and that holds only
        // fixed points.  Its fixed-point nodes were added above, so the mesh is not empty.
        if ( GetMeshPtr()->m_FeaOffBodyFixPointNodeVec.empty() )
        {
            m_FeaMeshInProgress = false;
            addOutputText( "Error: No Nodes in Mesh\n" );
        }
        return;
    }

    //==== Build Map ====//
    PntNodeCloud pnCloud;
    pnCloud.AddPntNodes( all_pnt_vec );

    //==== Compute Tol ====//
    double tol = PT_MERGE_TOL;

    //==== Use NanoFlann to Find Close Points and Group ====//
    IndexPntNodes( pnCloud, tol );

    //==== Load Used Nodes ====//
    vector < vec3d > node_vec;
    vector < vec2d > new_uw_vec;
    vector < int > index_vec;
    vector < int > new_uw_surf_ind_vec;
    node_vec.reserve( pnCloud.m_NumUsedPts );
    new_uw_vec.reserve( pnCloud.m_NumUsedPts );
    index_vec.reserve( pnCloud.m_NumUsedPts );
    new_uw_surf_ind_vec.reserve( pnCloud.m_NumUsedPts );

    for ( size_t i = 0; i < (int)all_pnt_vec.size(); i++ )
    {
        if ( pnCloud.UsedNode( i ) )
        {
            node_vec.push_back( all_pnt_vec[i] );
            new_uw_vec.push_back( all_uw_vec[i] );
            new_uw_surf_ind_vec.push_back( uw_surf_ind_vec[i] );
        }
    }

    //==== Set Adjusted Node IDs ====//
    for ( size_t i = 0; i < (int)all_pnt_vec.size(); i++ )
    {
        index_vec.push_back( pnCloud.GetNodeUsedIndex( i ) );
    }

    for ( size_t j = 0; j < all_face_vec.size(); j++ )
    {
        all_face_vec[j].ind0 = index_vec[ all_face_vec[j].ind0 ];
        all_face_vec[j].ind1 = index_vec[ all_face_vec[j].ind1 ];
        all_face_vec[j].ind2 = index_vec[ all_face_vec[j].ind2 ];

        if ( all_face_vec[j].m_isQuad )
        {
            all_face_vec[j].ind3 = index_vec[ all_face_vec[j].ind3 ];
        }
    }

    for ( int i = 0; i < (int)all_face_vec.size(); i++ )
    {
        vec3d pnt0 = node_vec[all_face_vec[i].ind0];
        vec3d pnt1 = node_vec[all_face_vec[i].ind1];
        vec3d pnt2 = node_vec[all_face_vec[i].ind2];

        if ( all_face_vec[i].CheckDegen() )
        {
            printf( "Degenerate face detected\n" );
            printf( "face: %d nodes: %d %d %d ", i, all_face_vec[i].ind0, all_face_vec[i].ind1, all_face_vec[i].ind2 );

            if ( all_face_vec[i].m_isQuad )
            {
                printf( "%d\n", all_face_vec[i].ind3 );
            }
            else
            {
                printf( "\n" );
            }
            pnt0.print( "p0 " );
            pnt1.print( "p1 " );
            pnt2.print( "p2 " );

            if ( all_face_vec[i].m_isQuad )
            {
                const vec3d& pnt3 = node_vec[all_face_vec[i].ind3];
                pnt3.print( "p3 " );
            }
            printf( "\n\n" );
        }
    }

    // Build FeaTris.  A face is projected onto its own surface, which only one thread may
    // evaluate at a time, so the surfaces are taken side by side.
    vector < FeaElement* > face_elem( all_face_vec.size(), nullptr );
    int nsurf = (int)m_SurfVec.size();
    RunStage( "Build FEA Elements", nsurf, [&]( int isurf )
    {
        for ( int i = face_start[isurf]; i < face_start[isurf + 1]; i++ )
        {
            face_elem[i] = BuildFeaShellElement( i, all_face_vec, tri_surf_ind_vec, node_vec, new_uw_vec, new_uw_surf_ind_vec, highorder );
        }
    } );

    GetMeshPtr()->m_FeaElementVec.reserve( GetMeshPtr()->m_FeaElementVec.size() + all_face_vec.size() );
    for ( int i = 0; i < (int)all_face_vec.size(); i++ )
    {
        if ( all_face_vec[i].m_isQuad )
        {
            GetMeshPtr()->m_NumQuads++;
        }
        else
        {
            GetMeshPtr()->m_NumTris++;
        }

        GetMeshPtr()->m_FeaElementVec.push_back( face_elem[i] );
        GetMeshPtr()->m_NumEls++;
    }
}

// Adds a node for each fixed point copy that no meshed surface holds.  An off-body point never
// lies on a surface.  An on-body point lies on its parent part's surfaces, but when all of them
// are ignored (a removed skin or cap) their faces are deleted and the point's node goes with them.
void FeaMeshMgrSingleton::AddFreeFixPointNodes()
{
    for ( size_t n = 0; n < GetMeshPtr()->m_NumFeaFixPoints; n++ )
    {
        const FixPoint &fxpt = GetMeshPtr()->m_FixPntVec[n];

        for ( size_t j = 0; j < fxpt.m_Pnt.size(); j++ )
        {
            bool free_pt = !fxpt.m_OnBody;

            if ( fxpt.m_OnBody )
            {
                free_pt = true;
                if ( j < fxpt.m_SurfInd.size() )
                {
                    for ( size_t k = 0; k < fxpt.m_SurfInd[j].size(); k++ )
                    {
                        int isurf = fxpt.m_SurfInd[j][k];
                        if ( isurf >= 0 && isurf < (int)m_SurfVec.size() && !m_SurfVec[isurf]->GetIgnoreSurfFlag() )
                        {
                            free_pt = false;
                            break;
                        }
                    }
                }
            }

            if ( free_pt )
            {
                GetMeshPtr()->m_FeaOffBodyFixPointNodeVec.push_back( new FeaNode( fxpt.m_Pnt[j] ) );
            }
        }
    }
}

// Lays out the beam elements of each poly beam.  Each segment is split into elements whose
// lengths follow the structure's mesh density (the target length at each point, between the
// minimum and maximum edge lengths), with stations forced at the segment ends and, for a half
// mesh, where the segment crosses the symmetry plane.  Elements of a half mesh at y < 0 are left
// out.  Trim parts never remove poly beam elements.
void FeaMeshMgrSingleton::AddStructurePolyBeams()
{
    m_PolyBeamElemVec.clear();

    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( !fea_struct || !GetMeshPtr() )
    {
        return;
    }

    double scale = GetMeshPtr()->m_LenScale;
    SimpleGridDensity* gd = GetGridDensityPtr();

    // The density is scaled up for quads (see TransferMeshSettings); beams follow the edge
    // lengths asked for.
    double lenfac = 1.0;
    if ( GetMeshPtr()->m_StructSettings.m_ConvertToQuadsFlag )
    {
        lenfac = 1.0 / 2.536;
    }
    double baselen = gd->GetBaseLen() * lenfac;
    double minlen = std::min( gd->m_MinLen * lenfac, baselen );
    if ( minlen <= 0 )
    {
        minlen = 1e-3 * baselen;
    }
    bool half = GetMeshPtr()->m_StructSettings.m_HalfMeshFlag;

    char buf[512];
    vector < FeaPart* > fea_part_vec = fea_struct->GetFeaPartVec();

    for ( int ipart = 0; ipart < (int)fea_part_vec.size(); ipart++ )
    {
        FeaPolyBeam* pbeam = dynamic_cast < FeaPolyBeam* > ( fea_part_vec[ipart] );
        if ( !pbeam )
        {
            continue;
        }

        // Stations of the fixed points that lie on this beam, by segment.
        vector < vector < double > > tfix( pbeam->NumSegments() );
        for ( size_t j = 0; j < fea_part_vec.size(); j++ )
        {
            FeaFixPoint* fp = dynamic_cast < FeaFixPoint* > ( fea_part_vec[j] );
            if ( fp && fp->m_FixedPointType() == vsp::FEA_FIX_PT_ON_BODY && fp->GetParentPolyBeam() == pbeam )
            {
                vec3d pnt, dir;
                int ifs;
                double tf;
                if ( pbeam->GetPosAtU( fp->m_PosU(), scale, pnt, dir, ifs, tf ) && ifs >= 0 && ifs < (int)tfix.size() )
                {
                    tfix[ifs].push_back( tf );
                }
            }
        }

        for ( int iseg = 0; iseg < pbeam->NumSegments(); iseg++ )
        {
            PolyBeamSegment* seg = pbeam->GetSegment( iseg );
            vec3d p0, p1;
            if ( !seg || !pbeam->GetSegmentEnds( iseg, scale, p0, p1 ) )
            {
                snprintf( buf, sizeof( buf ), "Warning: %s segment %d has a missing end point and is not meshed.\n", pbeam->GetName().c_str(), iseg );
                addOutputText( string( buf ) );
                continue;
            }

            double len = dist( p0, p1 );
            if ( len < FLT_EPSILON )
            {
                snprintf( buf, sizeof( buf ), "Warning: %s segment %d has zero length and is not meshed.\n", pbeam->GetName().c_str(), iseg );
                addOutputText( string( buf ) );
                continue;
            }
            vec3d dir = ( p1 - p0 ) / len;

            // Forced stations.
            vector < double > tforce;
            tforce.push_back( 0.0 );
            tforce.push_back( 1.0 );
            if ( half && p0.y() * p1.y() < 0 )
            {
                tforce.push_back( p0.y() / ( p0.y() - p1.y() ) );
            }
            for ( size_t k = 0; k < tfix[iseg].size(); k++ )
            {
                tforce.push_back( tfix[iseg][k] );
            }
            std::sort( tforce.begin(), tforce.end() );

            // Equidistribute 1/h between each pair of forced stations.
            vector < double > tvec;
            tvec.push_back( 0.0 );
            for ( size_t k = 1; k < tforce.size(); k++ )
            {
                double ta = tforce[k - 1];
                double tb = tforce[k];
                double sublen = ( tb - ta ) * len;
                if ( sublen < FLT_EPSILON )
                {
                    continue;
                }

                int nsamp = std::max( 2, std::min( 1000, (int)ceil( 2.0 * sublen / minlen ) ) );
                vector < double > cum( nsamp + 1, 0.0 );
                double hprev = 0;
                for ( int m = 0; m <= nsamp; m++ )
                {
                    vec3d pos = p0 + ( p1 - p0 ) * ( ta + ( tb - ta ) * m / (double)nsamp );
                    double h = gd->GetTargetLen( pos ) * lenfac;
                    h = std::max( minlen, std::min( baselen, h ) );
                    if ( m > 0 )
                    {
                        cum[m] = cum[m - 1] + 0.5 * ( 1.0 / hprev + 1.0 / h ) * sublen / nsamp;
                    }
                    hprev = h;
                }

                int nel = std::max( 1, (int)std::lround( cum[nsamp] ) );
                int m = 0;
                for ( int e = 1; e < nel; e++ )
                {
                    double target = cum[nsamp] * e / nel;
                    while ( m < nsamp && cum[m + 1] < target )
                    {
                        m++;
                    }
                    double f = ( target - cum[m] ) / std::max( cum[m + 1] - cum[m], 1e-300 );
                    tvec.push_back( ta + ( tb - ta ) * ( m + f ) / nsamp );
                }
                tvec.push_back( tb );
            }

            // The orientation vector at a station; when it is undefined or along the beam, the
            // global axis farthest from the beam is used so the element can still be written.
            bool warned = false;
            auto station_norm = [&]( double t )
            {
                vec3d n;
                if ( !pbeam->CompSegNormal( iseg, t, n ) )
                {
                    double ax = std::abs( dir.x() ), ay = std::abs( dir.y() ), az = std::abs( dir.z() );
                    if ( ax <= ay && ax <= az )
                    {
                        n = vec3d( 1, 0, 0 );
                    }
                    else if ( ay <= az )
                    {
                        n = vec3d( 0, 1, 0 );
                    }
                    else
                    {
                        n = vec3d( 0, 0, 1 );
                    }
                    if ( !warned )
                    {
                        warned = true;
                        snprintf( buf, sizeof( buf ), "Warning: %s segment %d orientation is undefined or along the beam; using global axis (%g, %g, %g).\n",
                                  pbeam->GetName().c_str(), iseg, n.x(), n.y(), n.z() );
                        addOutputText( string( buf ) );
                    }
                }
                return n;
            };

            double ytol = 1e-9 * std::max( 1.0, len );
            int nel = (int)tvec.size() - 1;
            for ( int e = 0; e < nel; e++ )
            {
                PolyBeamElemDef def;
                def.m_P0 = p0 + ( p1 - p0 ) * tvec[e];
                def.m_P1 = p0 + ( p1 - p0 ) * tvec[e + 1];
                if ( e == 0 )
                {
                    def.m_P0 = p0;
                }
                if ( e == nel - 1 )
                {
                    def.m_P1 = p1;
                }

                if ( half && 0.5 * ( def.m_P0.y() + def.m_P1.y() ) < -ytol )
                {
                    continue;
                }

                def.m_N0 = station_norm( tvec[e] );
                def.m_N1 = station_norm( tvec[e + 1] );
                def.m_PartIndex = ipart;
                def.m_SegIndex = iseg;
                def.m_PinA = ( e == 0 ) ? seg->m_PinA() : 0;
                def.m_PinB = ( e == nel - 1 ) ? seg->m_PinB() : 0;
                m_PolyBeamElemVec.push_back( def );
            }
        }
    }
}

// Makes the beam elements laid out by AddStructurePolyBeams.  Each segment is its own chain, so
// it is written with its own beam property and element set.
void FeaMeshMgrSingleton::BuildPolyBeamElements()
{
    bool pins = false;
    for ( size_t i = 0; i < m_PolyBeamElemVec.size(); i++ )
    {
        PolyBeamElemDef &def = m_PolyBeamElemVec[i];

        FeaBeam* beam = new FeaBeam;
        beam->Create( def.m_P0, def.m_P1, def.m_N0, def.m_N1 );
        beam->SetFeaPartIndex( def.m_PartIndex );
        beam->SetFeaPartSurfNum( 0 );
        beam->SetChainIndex( def.m_SegIndex );
        beam->m_PinA = def.m_PinA;
        beam->m_PinB = def.m_PinB;
        pins = pins || def.m_PinA > 0 || def.m_PinB > 0;

        GetMeshPtr()->m_FeaElementVec.push_back( beam );
        GetMeshPtr()->m_NumBeams++;
    }

    if ( pins )
    {
        addOutputText( "Note: poly beam pin flags are written to NASTRAN (CBAR PA/PB) only; CalculiX beams have no end releases.\n" );
    }
}

// The shell element for face i of all_face_vec, which lies on surface tri_surf_ind_vec[i].
FeaElement* FeaMeshMgrSingleton::BuildFeaShellElement( int i, vector < SimpFace > &all_face_vec, const vector < int > &tri_surf_ind_vec, vector < vec3d > &node_vec, const vector < vec2d > &new_uw_vec, const vector < int > &new_uw_surf_ind_vec, bool highorder )
{
    vec3d pnt0 = node_vec[all_face_vec[i].ind0];
    vec3d pnt1 = node_vec[all_face_vec[i].ind1];
    vec3d pnt2 = node_vec[all_face_vec[i].ind2];

    vec3d avg_pnt;
    if ( all_face_vec[i].m_isQuad )
    {
        const vec3d& pnt3 = node_vec[all_face_vec[i].ind3];
        avg_pnt = ( pnt0 + pnt1 + pnt2 + pnt3 ) / 4.0;
    }
    else
    {
        avg_pnt = ( pnt0 + pnt1 + pnt2 ) / 3.0;
    }

    // Determine initial guess for uw near SimpTri center (uw points defining SimpTri can be from different surfaces after adjustments) 
    vec2d uw_guess;

    if ( tri_surf_ind_vec[i] == new_uw_surf_ind_vec[all_face_vec[i].ind0] )
    {
        uw_guess = new_uw_vec[all_face_vec[i].ind0];
    }
    else if ( tri_surf_ind_vec[i] == new_uw_surf_ind_vec[all_face_vec[i].ind1] )
    {
        uw_guess = new_uw_vec[all_face_vec[i].ind1];
    }
    else if ( tri_surf_ind_vec[i] == new_uw_surf_ind_vec[all_face_vec[i].ind2] )
    {
        uw_guess = new_uw_vec[all_face_vec[i].ind2];
    }
    else if ( all_face_vec[i].m_isQuad && tri_surf_ind_vec[i] == new_uw_surf_ind_vec[all_face_vec[i].ind3] )
    {
        uw_guess = new_uw_vec[all_face_vec[i].ind3];
    }
    else
    {
        uw_guess.set_x( m_SurfVec[tri_surf_ind_vec[i]]->GetSurfCore()->GetMidU() );
        uw_guess.set_y( m_SurfVec[tri_surf_ind_vec[i]]->GetSurfCore()->GetMidW() );
    }

    FeaElement* elem = nullptr;
    if( all_face_vec[i].m_isQuad )
    {
        elem = new FeaQuad;
        ((FeaQuad*)elem)->Create( node_vec[all_face_vec[i].ind0], node_vec[all_face_vec[i].ind1], node_vec[all_face_vec[i].ind2], node_vec[all_face_vec[i].ind3], highorder );
    }
    else
    {
        elem = new FeaTri;
        ((FeaTri*)elem)->Create( node_vec[all_face_vec[i].ind0], node_vec[all_face_vec[i].ind1], node_vec[all_face_vec[i].ind2], highorder );
    }
    elem->SetFeaPartIndex( m_SurfVec[tri_surf_ind_vec[i]]->GetFeaPartIndex() );
    elem->SetFeaPartSurfNum( m_SurfVec[tri_surf_ind_vec[i]]->GetFeaPartSurfNum() );
    elem->SetReason( all_face_vec[i].m_reason );

    vec2d closest_uw = m_SurfVec[tri_surf_ind_vec[i]]->ClosestUW( avg_pnt, uw_guess[0], uw_guess[1] );

    // Determine tangent u-direction for orientation vector at tri midpoint
    vec3d orient_vec = m_SurfVec[tri_surf_ind_vec[i]]->GetFeaElementOrientation( closest_uw[0], closest_uw[1] );

    // Check for subsurface:
    if ( all_face_vec[i].m_Tags.size() == 2 )
    {
        // First index of m_Tags is the parent surface.  Second index is the tag of a subsurface, set in
        // CfdMeshMgrSingleton::SetSimpSubSurfTags().
        int ssindex = SimpSubSurfIndexFromTag( m_SimpleSubSurfaceVec, all_face_vec[i].m_Tags[1] );

        if ( ssindex >= 0 )
        {
            elem->SetFeaSSIndex( ssindex );

            int type = m_SimpleSubSurfaceVec[ssindex].GetFeaOrientationType();
            vector < vec3d > ovec = m_SimpleSubSurfaceVec[ssindex].GetFeaOrientationVec();
            int surf_num = m_SurfVec[tri_surf_ind_vec[i]]->GetFeaPartSurfNum();
            const vec3d& defaultorientation = ovec[ surf_num ];
            orient_vec = m_SurfVec[tri_surf_ind_vec[i]]->GetFeaElementOrientation( closest_uw[0], closest_uw[1], type, defaultorientation );
        }
        if ( false ) // else
        {
            printf( "Error:  Failed to match subsurface for element properties.\n" );
        }
    }
    else if ( all_face_vec[i].m_Tags.size() > 2 )
    {
        // Give priority to first tagged subsurface in the event of overlap.  Potential to do something more sophisticated later.
        int ssindex = SimpSubSurfIndexFromTag( m_SimpleSubSurfaceVec, all_face_vec[i].m_Tags[1] );

        if ( ssindex >= 0 )
        {
            elem->SetFeaSSIndex( ssindex );

            int type = m_SimpleSubSurfaceVec[ssindex].GetFeaOrientationType();
            vector < vec3d > ovec = m_SimpleSubSurfaceVec[ssindex].GetFeaOrientationVec();
            int surf_num = m_SurfVec[tri_surf_ind_vec[i]]->GetFeaPartSurfNum();
            const vec3d& defaultorientation = ovec[ surf_num ];
            orient_vec = m_SurfVec[tri_surf_ind_vec[i]]->GetFeaElementOrientation( closest_uw[0], closest_uw[1], type, defaultorientation );
        }
        if ( false ) // else
        {
            printf( "Error:  Failed to match subsurface for element properties.\n" );
        }
    }

    // Project orientation vector into plane of element.  Will be trivial for u-direction orientation, but
    // should allow NASTRAN and CalculiX equivalence for other cases.
    vec3d norm = m_SurfVec[tri_surf_ind_vec[i]]->GetSurfCore()->CompNorm( closest_uw[0], closest_uw[1] );
    orient_vec = proj_vec_to_plane( orient_vec, norm );

    orient_vec.normalize();

    elem->m_Orientation = orient_vec;

    return elem;
}

void FeaMeshMgrSingleton::SetFixPointSurfaceNodes()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    for ( size_t n = 0; n < GetMeshPtr()->m_NumFeaFixPoints; n++ )
    {
        FixPoint fxpt = GetMeshPtr()->m_FixPntVec[n];

        if ( fxpt.m_OnBody )
        {
            for ( size_t j = 0; j < fxpt.m_SurfInd.size(); j++ )
            {
                if ( fxpt.m_BorderFlag[j] == SURFACE_FIX_POINT && fxpt.m_SurfInd[j].size() == 1 )
                {
                    if ( fxpt.m_SurfInd[j][0] >= 0 )
                    {
                        string fix_point_name = GetMeshPtr()->m_FeaPartNameVec[ fxpt.m_FeaPartIndex ];

                        if ( m_SurfVec[ fxpt.m_SurfInd[j][0] ]->GetMesh()->SetFixPoint( fxpt.m_Pnt[j],
                                 FixPointPatchUW( m_SurfVec[ fxpt.m_SurfInd[j][0] ], fxpt.m_UW ) ) )
                        {
                            // No message on success.
                        }
                        else
                        {
                            string message = "\tNo node found for " + fix_point_name + ". Adjust GridDensity.\n";
                            addOutputText( message );
                        }
                    }
                }
            }
        }
    }
}

// Called first from SurfaceIntersectionMgr::Intersect()
void FeaMeshMgrSingleton::SetFixPointBorderNodes()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    addOutputText( "SetFixPointBorderNodes\n" );

    for ( size_t n = 0; n < GetMeshPtr()->m_NumFeaFixPoints; n++ )
    {
        FixPoint fxpt = GetMeshPtr()->m_FixPntVec[n];

        if ( fxpt.m_OnBody )
        {
            // Identify and set FeaFixPoints on border curves
            for ( size_t j = 0; j < fxpt.m_SurfInd.size(); j++ )
            {
                // Only check for FeaFixPoints on two surfaces. Nodes are automatically set for more than two surface intersections
                if ( fxpt.m_BorderFlag[j] == BORDER_FIX_POINT && fxpt.m_SurfInd[j].size() == 2 )
                {
                    bool split = false;
                    list< ISegChain* >::iterator c;
                    for ( c = m_ISegChainList.begin(); c != m_ISegChainList.end(); ++c )
                    {
                        if (( ( *c )->m_SurfA == m_SurfVec[fxpt.m_SurfInd[j][1]] && ( *c )->m_SurfB == m_SurfVec[fxpt.m_SurfInd[j][0]] ) ||
                            ( ( *c )->m_SurfA == m_SurfVec[fxpt.m_SurfInd[j][0]] && ( *c )->m_SurfB == m_SurfVec[fxpt.m_SurfInd[j][1]] ) )
                        {
                            vec2d closest_uwA, closest_uwB;

                            vec2d puwA = FixPointPatchUW( ( *c )->m_SurfA, fxpt.m_UW );
                            vec2d puwB = FixPointPatchUW( ( *c )->m_SurfB, fxpt.m_UW );

                            if ( ( *c )->m_SurfA->ValidUW( puwA ) )
                            {
                                closest_uwA = ( *c )->m_SurfA->ClosestUW( fxpt.m_Pnt[j], puwA[0], puwA[1] );
                            }
                            else
                            {
                                closest_uwA = ( *c )->m_SurfA->ClosestUW( fxpt.m_Pnt[j] );
                            }

                            if ( ( *c )->m_SurfB->ValidUW( puwB ) )
                            {
                                closest_uwB = ( *c )->m_SurfB->ClosestUW( fxpt.m_Pnt[j], puwB[0], puwB[1] );
                            }
                            else
                            {
                                closest_uwB = ( *c )->m_SurfB->ClosestUW( fxpt.m_Pnt[j] );
                            }

                            Puw* p0 = nullptr;
                            Puw* p1 = nullptr;

                            if ( ( *c )->m_SurfA->ValidUW( closest_uwA ) )
                            {
                                p0 = new Puw( ( *c )->m_SurfA, closest_uwA );
                            }
                            if ( ( *c )->m_SurfB->ValidUW( closest_uwB ) )
                            {
                                p1 = new Puw( ( *c )->m_SurfB, closest_uwB );
                            }

                            bool success = false;

                            if ( p0 )
                            {
                                success = ( *c )->AddBorderSplit( p0 );
                            }
                            if ( p1 && !success )
                            {
                                success = ( *c )->AddBorderSplit( p1 );
                            }

                            if ( success )
                            {
                                string fix_point_name = GetMeshPtr()->m_FeaPartNameVec[fxpt.m_FeaPartIndex];
                                string message = "\tBorder Intersect Point Set for " + fix_point_name + "\n";
                                addOutputText( message );
                                split = true;
                            }

                            // AddBorderSplit copies the u,w, so the Puws are freed either way.
                            delete p0;
                            delete p1;
                        }

                        if ( split )
                        {
                            break;
                        }
                    }
                }
            }
        }
    }
}

// Called immediately next from SurfaceIntersectionMgr::Intersect()
void FeaMeshMgrSingleton::CheckFixPointIntersects()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    addOutputText( "CheckFixPointIntersects\n" );
    // Identify and set FeaFixPoints on intersection curves

    for ( size_t n = 0; n < GetMeshPtr()->m_NumFeaFixPoints; n++ )
    {
        FixPoint fxpt = GetMeshPtr()->m_FixPntVec[n];

        if ( fxpt.m_OnBody )
        {
            for ( size_t j = 0; j < fxpt.m_SurfInd.size(); j++ )
            {
                bool split = false;
                list< ISegChain* >::iterator c;
                for ( c = m_ISegChainList.begin(); c != m_ISegChainList.end(); ++c )
                {
                    Puw* p0 = nullptr;
                    Puw* p1 = nullptr;
                    bool success = false;
                    double tol = 1e-3;

                    if ( !( *c )->m_BorderFlag && fxpt.m_SurfInd[j].size() == 1 )
                    {
                        if ( fxpt.m_SurfInd[j][0] >= 0 )
                        {
                            if ( ( *c )->m_SurfA != ( *c )->m_SurfB ) // Check for intersection between two FeaPart surfaces
                            {
                                if ( ( *c )->m_SurfA == m_SurfVec[fxpt.m_SurfInd[j][0]] )
                                {
                                    vec2d closest_uw = ( *c )->m_SurfB->ClosestUW( fxpt.m_Pnt[j] );
                                    vec3d closest_pnt = ( *c )->m_SurfB->CompPnt( closest_uw[0], closest_uw[1] );

                                    if ( ( *c )->m_SurfA->GetCompID() < 0 ) // Looser tolerance for FeaParts
                                    {
                                        tol = 1e-2;
                                    }

                                    // Compare FeaFixPoint to closest point on other surface
                                    if ( dist( closest_pnt, fxpt.m_Pnt[j] ) <= tol )
                                    {
                                        vec2d puwA = FixPointPatchUW( ( *c )->m_SurfA, fxpt.m_UW );
                                        vec2d closest_uwA = ( *c )->m_SurfA->ClosestUW( fxpt.m_Pnt[j], puwA[0], puwA[1] );
                                        vec2d closest_uwB = closest_uw;

                                        if ( ( *c )->m_SurfA->ValidUW( closest_uwA ) )
                                        {
                                            p0 = new Puw( ( *c )->m_SurfA, closest_uwA );
                                        }
                                        if ( ( *c )->m_SurfB->ValidUW( closest_uwB ) )
                                        {
                                            p1 = new Puw( ( *c )->m_SurfB, closest_uwB );
                                        }

                                        if ( p0 )
                                        {
                                            success = ( *c )->AddBorderSplit( p0 );
                                        }
                                        if ( p1 && !success )
                                        {
                                            success = ( *c )->AddBorderSplit( p1 );
                                        }
                                    }
                                }
                                else if ( ( *c )->m_SurfB == m_SurfVec[fxpt.m_SurfInd[j][0]] )
                                {
                                    vec2d closest_uw = ( *c )->m_SurfA->ClosestUW( fxpt.m_Pnt[j] );
                                    vec3d closest_pnt = ( *c )->m_SurfA->CompPnt( closest_uw[0], closest_uw[1] );

                                    if ( ( *c )->m_SurfB->GetCompID() < 0 ) // Looser tolerance for FeaParts
                                    {
                                        tol = 1e-2;
                                    }

                                    // Compare FeaFixPoint to closest point on other surface
                                    if ( dist( closest_pnt, fxpt.m_Pnt[j] ) <= tol )
                                    {
                                        vec2d closest_uwA = closest_uw;
                                        vec2d puwB = FixPointPatchUW( ( *c )->m_SurfB, fxpt.m_UW );
                                        vec2d closest_uwB = ( *c )->m_SurfB->ClosestUW( fxpt.m_Pnt[j], puwB[0], puwB[1] );

                                        if ( ( *c )->m_SurfA->ValidUW( closest_uwA ) )
                                        {
                                            p0 = new Puw( ( *c )->m_SurfA, closest_uwA );
                                        }
                                        if ( ( *c )->m_SurfB->ValidUW( closest_uwB ) )
                                        {
                                            p1 = new Puw( ( *c )->m_SurfB, closest_uwB );
                                        }

                                        if ( p0 )
                                        {
                                            success = ( *c )->AddBorderSplit( p0 );
                                        }
                                        if ( p1 && !success )
                                        {
                                            success = ( *c )->AddBorderSplit( p1 );
                                        }
                                    }
                                }
                            }
                            else if ( ( *c )->m_SurfA == ( *c )->m_SurfB && ( *c )->m_SurfA == m_SurfVec[fxpt.m_SurfInd[j][0]] ) // Indicates SubSurface Edge
                            {
                                double closest_dist = FLT_MAX;
                                double ss_tol = tol;

                                // Straight ISeg chords on curved constant-U/W subsurface lines can be far from
                                // the true edge in 3D.  Use a looser tolerance on wing skins.
                                if ( ( *c )->m_SurfA->GetCompID() >= 0 )
                                {
                                    ss_tol = 1e-1;
                                }

                                for ( size_t m = 0; m < ( *c )->m_ISegVec.size(); m++ )
                                {
                                    vec3d ipnt0 = ( *c )->m_ISegVec[m]->m_IPnt[0]->m_Pnt;
                                    vec3d ipnt1 = ( *c )->m_ISegVec[m]->m_IPnt[1]->m_Pnt;

                                    // Find perpendicular distance from FeaFixPoint to ISeg
                                    double distance = ( cross(( fxpt.m_Pnt[j] - ipnt0 ), ( fxpt.m_Pnt[j] - ipnt1 ) ).mag() ) / ( ( ipnt1 - ipnt0 ).mag() );

                                    if ( distance <= closest_dist )
                                    {
                                        closest_dist = distance;
                                    }
                                }

                                if ( closest_dist < ss_tol )
                                {
                                    vec2d puwA = FixPointPatchUW( ( *c )->m_SurfA, fxpt.m_UW );
                                    vec2d puwB = FixPointPatchUW( ( *c )->m_SurfB, fxpt.m_UW );
                                    vec2d closest_uwA = ( *c )->m_SurfA->ClosestUW( fxpt.m_Pnt[j], puwA[0], puwA[1] );
                                    vec2d closest_uwB = ( *c )->m_SurfB->ClosestUW( fxpt.m_Pnt[j], puwB[0], puwB[1] );

                                    if ( ( *c )->m_SurfA->ValidUW( closest_uwA ) )
                                    {
                                        p0 = new Puw( ( *c )->m_SurfA, closest_uwA );
                                    }
                                    if ( ( *c )->m_SurfB->ValidUW( closest_uwB ) )
                                    {
                                        p1 = new Puw( ( *c )->m_SurfB, closest_uwB );
                                    }

                                    if ( p0 )
                                    {
                                        success = ( *c )->AddBorderSplit( p0 );
                                    }
                                    if ( p1 && !success )
                                    {
                                        success = ( *c )->AddBorderSplit( p1 );
                                    }
                                }
                            }

                            if ( success )
                            {
                                GetMeshPtr()->m_FixPntVec[n].m_BorderFlag[j] = INTERSECT_FIX_POINT;

                                string fix_point_name = GetMeshPtr()->m_FeaPartNameVec[fxpt.m_FeaPartIndex];
                                string message = "\tIntersection Found for " + fix_point_name + "\n";
                                addOutputText( message );
                                split = true;
                            }

                            // AddBorderSplit copies the u,w, so the Puws are freed either way.
                            delete p0;
                            delete p1;
                        }
                    }
                    else if ( ( *c )->m_BorderFlag && ( *c )->m_SurfA == ( *c )->m_SurfB &&
                              fxpt.m_SurfInd[j].size() == 1 && fxpt.m_SurfInd[j][0] >= 0 &&
                              ( *c )->m_SurfA == m_SurfVec[fxpt.m_SurfInd[j][0]] )
                    {
                        // A border chain with the same surface on both sides is an open edge of
                        // that surface, such as the end of a Stack with no end cap.  A fixed point
                        // there lies on one patch only, so SetFixPointBorderNodes does not see it,
                        // and the edge is meshed from its own coarse tessellation.  Split the edge
                        // at the fixed point so that it becomes a node of the edge.  A line
                        // subsurface placed on the edge is meshed as this chain too (see
                        // CheckSubSurfBorderIntersect), so this also puts the point on its beams.
                        Surf* surf = ( *c )->m_SurfA;
                        vec2d puw = FixPointPatchUW( surf, fxpt.m_UW );

                        if ( surf->ValidUW( puw ) &&
                             surf->GetSurfCore()->UWPointOnBorder( puw[0], puw[1], 1.0e-6 ) != SurfCore::NOBNDY )
                        {
                            Puw* pe = new Puw( surf, puw );

                            if ( ( *c )->AddBorderSplit( pe ) )
                            {
                                GetMeshPtr()->m_FixPntVec[n].m_BorderFlag[j] = INTERSECT_FIX_POINT;

                                string fix_point_name = GetMeshPtr()->m_FeaPartNameVec[fxpt.m_FeaPartIndex];
                                string message = "\tOpen Edge Point Set for " + fix_point_name + "\n";
                                addOutputText( message );
                                split = true;
                            }

                            delete pe;
                        }
                    }

                    if ( split )
                    {
                        break;
                    }
                }
            }
        }
    }
}

void FeaMeshMgrSingleton::CheckSubSurfBorderIntersect()
{
    // Collect all split points
    vector < vec3d > all_split_pnt_vec;
    vector < vec2d > all_split_uw_vec;
    list< ISegChain* >::iterator c;

    for ( c = m_ISegChainList.begin(); c != m_ISegChainList.end(); ++c )
    {
        for ( size_t i = 0; i < ( *c )->m_SplitVec.size(); i++ )
        {
            all_split_pnt_vec.push_back( ( *c )->m_SplitVec[i]->m_Pnt );
            all_split_uw_vec.push_back( ( *c )->m_SplitVec[i]->m_UW );
        }
    }

    for ( c = m_ISegChainList.begin(); c != m_ISegChainList.end(); ++c )
    {
        if ( ( *c )->m_BorderFlag && ( *c )->m_SurfA->GetCompID() == ( *c )->m_SurfB->GetCompID() && ( *c )->m_SSIntersectIndex < 0 )
        {
            // Match for split points for current ISegChain
            vector < vec3d > split_pnt_vec;
            vector < vec2d > split_uw_vec;

            for ( size_t i = 0; i < all_split_pnt_vec.size(); i++ )
            {
                if ( ( dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Pnt, all_split_pnt_vec[i] ) <= FLT_EPSILON ) ||
                    ( dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Pnt, all_split_pnt_vec[i] ) <= FLT_EPSILON ) )
                {
                    split_pnt_vec.push_back( all_split_pnt_vec[i] );
                    split_uw_vec.push_back( all_split_uw_vec[i] );
                }
            }

            vector < Surf* > surf_vec;
            surf_vec.resize( 2 );
            surf_vec[0] = ( *c )->m_SurfA;
            surf_vec[1] = ( *c )->m_SurfB;

            // Get the total min and max U/W for Surf A and B
            double tot_max_u = max( ( *c )->m_SurfA->GetSurfCore()->GetMaxU(), ( *c )->m_SurfB->GetSurfCore()->GetMaxU() );
            double tot_max_w = max( ( *c )->m_SurfA->GetSurfCore()->GetMaxW(), ( *c )->m_SurfB->GetSurfCore()->GetMaxW() );
            double tot_min_u = min( ( *c )->m_SurfA->GetSurfCore()->GetMinU(), ( *c )->m_SurfB->GetSurfCore()->GetMinU() );
            double tot_min_w = min( ( *c )->m_SurfA->GetSurfCore()->GetMinW(), ( *c )->m_SurfB->GetSurfCore()->GetMinW() );

            // Check for closedU and closedW surface
            bool closedW = false;
            bool closedU = false;
            
            vec3d min_min_A = ( *c )->m_SurfA->CompPnt( ( *c )->m_SurfA->GetSurfCore()->GetMinU(), ( *c )->m_SurfA->GetSurfCore()->GetMinW() );
            vec3d min_min_B = ( *c )->m_SurfB->CompPnt( ( *c )->m_SurfB->GetSurfCore()->GetMinU(), ( *c )->m_SurfB->GetSurfCore()->GetMinW() );
            vec3d min_max_A = ( *c )->m_SurfA->CompPnt( ( *c )->m_SurfA->GetSurfCore()->GetMinU(), ( *c )->m_SurfA->GetSurfCore()->GetMaxW() );
            vec3d min_max_B = ( *c )->m_SurfB->CompPnt( ( *c )->m_SurfB->GetSurfCore()->GetMinU(), ( *c )->m_SurfB->GetSurfCore()->GetMaxW() );
            vec3d max_min_A = ( *c )->m_SurfA->CompPnt( ( *c )->m_SurfA->GetSurfCore()->GetMaxU(), ( *c )->m_SurfA->GetSurfCore()->GetMinW() );
            vec3d max_min_B = ( *c )->m_SurfB->CompPnt( ( *c )->m_SurfB->GetSurfCore()->GetMaxU(), ( *c )->m_SurfB->GetSurfCore()->GetMinW() );
            vec3d max_max_A = ( *c )->m_SurfA->CompPnt( ( *c )->m_SurfA->GetSurfCore()->GetMaxU(), ( *c )->m_SurfA->GetSurfCore()->GetMaxW() );
            vec3d max_max_B = ( *c )->m_SurfB->CompPnt( ( *c )->m_SurfB->GetSurfCore()->GetMaxU(), ( *c )->m_SurfB->GetSurfCore()->GetMaxW() );

            if ( dist( min_min_A, min_max_B ) <= FLT_EPSILON && dist( max_min_A, max_max_B ) <= FLT_EPSILON )
            {
                closedW = true;
            }
            if ( dist( min_min_A, max_min_B ) <= FLT_EPSILON && dist( max_max_B, min_max_A ) <= FLT_EPSILON )
            {
                closedU = true;
            }

            // Check for magicV parm
            bool magicV = false;

            if ( ( ( std::abs( std::abs( ( *c )->m_SurfA->GetSurfCore()->GetMaxW() - ( *c )->m_SurfB->GetSurfCore()->GetMinW() ) - 2 * TMAGIC ) <= FLT_EPSILON ) )
                 && ( ( dist( min_max_A, min_min_B ) <= FLT_EPSILON ) && ( dist( max_max_A, max_min_B ) <= FLT_EPSILON ) ) )
            {
                magicV = true;
                tot_min_w -= TMAGIC;
                tot_max_w += TMAGIC;
            }

            int i = 0;

            while ( i < (int)surf_vec.size() && ( *c )->m_BorderFlag && ( *c )->m_SSIntersectIndex < 0 )
            {
                // Get all SubSurfaces for the specified geom
                vector < SimpleSubSurface > ss_vec = GetSimpSubSurfs( surf_vec[i]->GetGeomID(), surf_vec[i]->GetMainSurfID(), surf_vec[i]->GetCompID() );

                // Everything below this point -- the chain's split points, the surface
                // limits, the clamping -- is in the patch's parameters.  The subsurface is
                // in the Geom's, so it is clipped and converted per region up front and the
                // rest of the comparison is left to work in one space.
                vector < UWRegion > regvec = surf_vec[i]->GetUWRegionsOrWhole();

                int ss = 0;

                while ( ss < (int)ss_vec.size() && ( *c )->m_BorderFlag && ( *c )->m_SSIntersectIndex < 0 )
                {
                    if ( ss_vec[ss].m_CreateBeamElements ) // Only consider SubSurface if cap intersections is flagged
                    {
                      for ( int ir = 0; ir < (int)regvec.size() && ( *c )->m_BorderFlag && ( *c )->m_SSIntersectIndex < 0; ir++ )
                      {
                        const UWRegion &reg = regvec[ir];

                        // Splitting modifies the subsurface, so each region starts from a copy.
                        SimpleSubSurface ssurf = ss_vec[ss];

                        // Split SubSurfs
                        ssurf.SplitSegsU( reg.m_UMin );
                        ssurf.SplitSegsU( reg.m_UMax );
                        ssurf.SplitSegsW( reg.m_WMin );
                        ssurf.SplitSegsW( reg.m_WMax );

                        vector < vector< SSLineSeg > >& segsvec = ssurf.GetSplitSegs();

                        // Build Intersection Chains
                        int j = 0;

                        while ( j < (int)segsvec.size() && ( *c )->m_BorderFlag && ( *c )->m_SSIntersectIndex < 0 )
                        {
                            vector< SSLineSeg >& segs = segsvec[j];
                            int ls = 0;

                            while ( ls < (int)segs.size() && ( *c )->m_BorderFlag && ( *c )->m_SSIntersectIndex < 0 )
                            {
                                vec3d lp0 = segs[ls].GetP0();
                                vec3d lp1 = segs[ls].GetP1();

                                // Into the patch's parameters before anything is compared.
                                lp0 = vec3d( reg.ToPatchU( lp0.x() ), reg.ToPatchW( lp0.y() ), 0.0 );
                                lp1 = vec3d( reg.ToPatchU( lp1.x() ), reg.ToPatchW( lp1.y() ), 0.0 );

                                vec2d uw_pnt0 = vec2d( lp0.x(), lp0.y() );
                                vec2d uw_pnt1 = vec2d( lp1.x(), lp1.y() );

                                // Cap subsurface edge points to within min and max U/W.
                                if ( uw_pnt0[0] < tot_min_u && closedU )
                                {
                                    uw_pnt0[0] = tot_min_u;
                                }
                                else if ( uw_pnt0[0] > tot_max_u && closedU )
                                {
                                    uw_pnt0[0] = tot_max_u;
                                }

                                if ( uw_pnt1[0] < tot_min_u && closedU )
                                {
                                    uw_pnt1[0] = tot_min_u;
                                }
                                else if ( uw_pnt1[0] > tot_max_u && closedU )
                                {
                                    uw_pnt1[0] = tot_max_u;
                                }

                                if ( uw_pnt0[1] < tot_min_w && closedW )
                                {
                                    uw_pnt0[1] = tot_min_w;
                                }
                                else if ( uw_pnt0[1] > tot_max_w && closedW )
                                {
                                    uw_pnt0[1] = tot_max_w;
                                }

                                if ( uw_pnt1[1] < tot_min_w && closedW )
                                {
                                    uw_pnt1[1] = tot_min_w;
                                }
                                else if ( uw_pnt1[1] > tot_max_w && closedW )
                                {
                                    uw_pnt1[1] = tot_max_w;
                                }

                                // Check for constant u/w curve
                                vector < vec3d > uw_curve = ( *c )->m_ACurve.GetUWTessPnts();
                                bool const_u_curve = true;
                                bool const_w_curve = true;

                                for ( size_t uw = 0; uw < uw_curve.size() - 1; uw++ )
                                {
                                    if ( std::abs( uw_curve[uw][0] - uw_curve.back()[0] ) > FLT_EPSILON )
                                    {
                                        const_u_curve = false;
                                    }
                                    if ( std::abs( uw_curve[uw][1] - uw_curve.back()[1] ) > FLT_EPSILON )
                                    {
                                        const_w_curve = false;
                                    }
                                }

                                // Get limits of surface edges
                                double tol = 1e-6;
                                double min_u = surf_vec[i]->GetSurfCore()->GetMinU();
                                double min_w = surf_vec[i]->GetSurfCore()->GetMinW();
                                double max_u = surf_vec[i]->GetSurfCore()->GetMaxU();
                                double max_w = surf_vec[i]->GetSurfCore()->GetMaxW();

                                if ( magicV )
                                {
                                    min_w -= TMAGIC;
                                    max_w += TMAGIC;
                                }

                                if ( ( ( std::abs( uw_pnt0[0] - max_u ) < tol && std::abs( uw_pnt1[0] - max_u ) < tol ) ||
                                    ( std::abs( uw_pnt0[1] - max_w ) < tol && std::abs( uw_pnt1[1] - max_w ) < tol ) ||
                                     ( std::abs( uw_pnt0[0] - min_u ) < tol && std::abs( uw_pnt1[0] - min_u ) < tol ) ||
                                     ( std::abs( uw_pnt0[1] - min_w ) < tol && std::abs( uw_pnt1[1] - min_w ) < tol ) )
                                        && ssurf.GetPolyFlag() )
                                {
                                    if ( ( dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Puws[0]->m_UW, uw_pnt0 ) <= FLT_EPSILON
                                         && dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Puws.back()->m_UW, uw_pnt1 ) <= FLT_EPSILON )
                                         || ( dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Puws[0]->m_UW, uw_pnt1 ) <= FLT_EPSILON
                                         && dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Puws.back()->m_UW, uw_pnt0 ) <= FLT_EPSILON ) )
                                    {
                                        // The border curve is also a SubSurface intersection curve, and has not been split by other curves
                                        ( *c )->m_SSIntersectIndex = ss;
                                        ( *c )->m_BorderFlag = false;
                                        break;
                                    }
                                    else if ( uw_pnt0[0] > min_u - FLT_EPSILON && uw_pnt1[0] > min_u - FLT_EPSILON && uw_pnt0[0] < max_u + FLT_EPSILON && uw_pnt1[0] < max_u + FLT_EPSILON
                                              && uw_pnt0[1] > min_w - FLT_EPSILON && uw_pnt1[1] > min_w - FLT_EPSILON && uw_pnt0[1] < max_w + FLT_EPSILON && uw_pnt1[1] < max_w + FLT_EPSILON )
                                    {
                                        // Reset SSLineSeg points and check again for valid UW
                                        uw_pnt0 = vec2d( lp0.x(), lp0.y() );
                                        uw_pnt1 = vec2d( lp1.x(), lp1.y() );

                                        if ( uw_pnt0[0] < surf_vec[i]->GetSurfCore()->GetMinU() )
                                        {
                                            uw_pnt0[0] = surf_vec[i]->GetSurfCore()->GetMinU();
                                        }
                                        else if ( uw_pnt0[0] > surf_vec[i]->GetSurfCore()->GetMaxU() )
                                        {
                                            uw_pnt0[0] = surf_vec[i]->GetSurfCore()->GetMaxU();
                                        }

                                        if ( uw_pnt1[0] < surf_vec[i]->GetSurfCore()->GetMinU() )
                                        {
                                            uw_pnt1[0] = surf_vec[i]->GetSurfCore()->GetMinU();
                                        }
                                        else if ( uw_pnt1[0] > surf_vec[i]->GetSurfCore()->GetMaxU() )
                                        {
                                            uw_pnt1[0] = surf_vec[i]->GetSurfCore()->GetMaxU();
                                        }

                                        if ( uw_pnt0[1] < surf_vec[i]->GetSurfCore()->GetMinW() )
                                        {
                                            uw_pnt0[1] = surf_vec[i]->GetSurfCore()->GetMinW();
                                        }
                                        else if ( uw_pnt0[1] > surf_vec[i]->GetSurfCore()->GetMaxW() )
                                        {
                                            uw_pnt0[1] = surf_vec[i]->GetSurfCore()->GetMaxW();
                                        }

                                        if ( uw_pnt1[1] < surf_vec[i]->GetSurfCore()->GetMinW() )
                                        {
                                            uw_pnt1[1] = surf_vec[i]->GetSurfCore()->GetMinW();
                                        }
                                        else if ( uw_pnt1[1] > surf_vec[i]->GetSurfCore()->GetMaxW() )
                                        {
                                            uw_pnt1[1] = surf_vec[i]->GetSurfCore()->GetMaxW();
                                        }

                                        vec3d corner0 = surf_vec[i]->CompPnt( uw_pnt0[0], uw_pnt0[1] );
                                        vec3d corner1 = surf_vec[i]->CompPnt( uw_pnt1[0], uw_pnt1[1] );

                                        // Check if the subsurface edge matched the ISegChain
                                        if ( ( dist( ( *c )->m_TessVec[0]->m_Pnt, corner0 ) <= FLT_EPSILON
                                             && dist( ( *c )->m_TessVec.back()->m_Pnt, corner1 ) <= FLT_EPSILON )
                                                || ( dist( ( *c )->m_TessVec.back()->m_Pnt, corner0 ) <= FLT_EPSILON
                                             && dist( ( *c )->m_TessVec[0]->m_Pnt, corner1 ) <= FLT_EPSILON ) )
                                        {
                                            // The border curve is also a SubSurface intersection curve. The SubSurface edge may exceed the U/W limits of the parent surface
                                            ( *c )->m_SSIntersectIndex = ss;
                                            ( *c )->m_BorderFlag = false;
                                            break;
                                        }

                                        // Check that the endpoints of the subsurface edge are not equal and the edge is a constant U or W curve
                                        if ( (dist( corner0, corner1 ) > FLT_EPSILON ) && 
                                            ( ( const_u_curve && std::abs( uw_pnt0[0] - uw_pnt1[0] ) <= FLT_EPSILON ) ||
                                            ( const_w_curve && std::abs( uw_pnt0[1] - uw_pnt1[1] ) <= FLT_EPSILON ) ) )
                                        {
                                            // Check if a split point lies on subsurface edge
                                            int k = 0;

                                            while ( k < (int)split_pnt_vec.size() && ( *c )->m_BorderFlag && ( *c )->m_SSIntersectIndex < 0 )
                                            {
                                                bool split_on_ss_edge = false;

                                                // Check if the split point lies on the subsurface edge 
                                                if ( const_w_curve && ( ( std::abs( split_uw_vec[k][1] - uw_pnt0[1] ) <= FLT_EPSILON ) || ( closedW && ( std::abs( 0.0 - uw_pnt0[1] ) <= FLT_EPSILON ) ) ) &&
                                                    ( ( split_uw_vec[k][0] >= uw_pnt0[0] && split_uw_vec[k][0] <= uw_pnt1[0] ) ||
                                                        ( split_uw_vec[k][0] >= uw_pnt1[0] && split_uw_vec[k][0] <= uw_pnt0[0] ) ) )
                                                {
                                                    split_on_ss_edge = true;
                                                }
                                                else if ( const_u_curve && ( ( std::abs( split_uw_vec[k][0] - uw_pnt0[0] ) <= FLT_EPSILON ) || ( closedU && ( std::abs( 0.0 - uw_pnt0[0] ) <= FLT_EPSILON ) ) ) &&
                                                    ( ( split_uw_vec[k][1] >= uw_pnt0[1] && split_uw_vec[k][1] <= uw_pnt1[1] ) ||
                                                        ( split_uw_vec[k][1] >= uw_pnt1[1] && split_uw_vec[k][1] <= uw_pnt0[1] ) ) )
                                                {
                                                    split_on_ss_edge = true;
                                                }

                                                if ( split_on_ss_edge )
                                                {
                                                    if ( ( dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Pnt, split_pnt_vec[k] ) <= FLT_EPSILON
                                                            && dist( ( *c )->m_TessVec.back()->m_Pnt, corner1 ) <= FLT_EPSILON
                                                            && dist( ( *c )->m_TessVec[0]->m_Pnt, corner0 ) > FLT_EPSILON )
                                                            || ( dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Pnt, split_pnt_vec[k] ) <= FLT_EPSILON
                                                            && dist( ( *c )->m_TessVec[0]->m_Pnt, corner1 ) <= FLT_EPSILON
                                                            && dist( ( *c )->m_TessVec.back()->m_Pnt, corner0 ) > FLT_EPSILON ) )
                                                    {
                                                        // The border curve is also a SubSurface intersection curve and has been split
                                                        ( *c )->m_SSIntersectIndex = ss;
                                                        ( *c )->m_BorderFlag = false;
                                                        break;
                                                    }
                                                    else if ( ( dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Pnt, split_pnt_vec[k] ) <= FLT_EPSILON
                                                                && dist( ( *c )->m_TessVec.back()->m_Pnt, corner0 ) <= FLT_EPSILON
                                                                && dist( ( *c )->m_TessVec[0]->m_Pnt, corner1 ) > FLT_EPSILON )
                                                            || ( dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Pnt, split_pnt_vec[k] ) <= FLT_EPSILON
                                                                && dist( ( *c )->m_TessVec[0]->m_Pnt, corner0 ) <= FLT_EPSILON
                                                                && dist( ( *c )->m_TessVec.back()->m_Pnt, corner1 ) > FLT_EPSILON ) )
                                                    {
                                                        // The border curve is also a SubSurface intersection curve and has been split
                                                        ( *c )->m_SSIntersectIndex = ss;
                                                        ( *c )->m_BorderFlag = false;
                                                        break;
                                                    }
                                                }

                                                // Check if the subsurface edge is split by more than one point
                                                int n = 0;

                                                while ( n < (int)split_pnt_vec.size() && ( *c )->m_BorderFlag && ( *c )->m_SSIntersectIndex < 0 )
                                                {
                                                    split_on_ss_edge = false;

                                                    if ( const_w_curve && ( ( std::abs( split_uw_vec[n][1] - uw_pnt0[1] ) <= FLT_EPSILON ) || ( closedW && ( std::abs( 0.0 - uw_pnt0[1] ) <= FLT_EPSILON ) ) ) &&
                                                        ( ( ( split_uw_vec[k][0] >= uw_pnt0[0] && split_uw_vec[k][0] <= uw_pnt1[0] ) ||
                                                            ( split_uw_vec[k][0] >= uw_pnt1[0] && split_uw_vec[k][0] <= uw_pnt0[0] ) ) &&
                                                            ( ( split_uw_vec[n][0] >= uw_pnt0[0] && split_uw_vec[n][0] <= uw_pnt1[0] ) ||
                                                            ( split_uw_vec[n][0] >= uw_pnt1[0] && split_uw_vec[n][0] <= uw_pnt0[0] ) ) ) )
                                                    {
                                                        split_on_ss_edge = true;
                                                    }
                                                    else if ( const_u_curve && ( ( std::abs( split_uw_vec[n][0] - uw_pnt0[0] ) <= FLT_EPSILON ) || ( closedU && ( std::abs( 0.0 - uw_pnt0[0] ) <= FLT_EPSILON ) ) ) &&
                                                        ( ( ( split_uw_vec[k][1] >= uw_pnt0[1] && split_uw_vec[k][1] <= uw_pnt1[1] ) ||
                                                            ( split_uw_vec[k][1] >= uw_pnt1[1] && split_uw_vec[k][1] <= uw_pnt0[1] ) ) &&
                                                                ( ( split_uw_vec[n][1] >= uw_pnt0[1] && split_uw_vec[n][1] <= uw_pnt1[1] ) ||
                                                                ( split_uw_vec[n][1] >= uw_pnt1[1] && split_uw_vec[n][1] <= uw_pnt0[1] ) ) ) )
                                                    {
                                                        split_on_ss_edge = true;
                                                    }

                                                    if ( split_on_ss_edge && n != k )
                                                    {
                                                        if ( ( dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Pnt, split_pnt_vec[k] ) <= FLT_EPSILON
                                                                && dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Pnt, split_pnt_vec[n] ) <= FLT_EPSILON )
                                                                || ( dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Pnt, split_pnt_vec[k] ) <= FLT_EPSILON
                                                                && dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Pnt, split_pnt_vec[n] ) <= 2 * FLT_EPSILON ) )
                                                        {
                                                            // The border curve is also a SubSurface intersection curve and has been split
                                                            ( *c )->m_SSIntersectIndex = ss;
                                                            ( *c )->m_BorderFlag = false;
                                                            break;
                                                        }
                                                        else if ( ( dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Pnt, split_pnt_vec[n] ) <= FLT_EPSILON
                                                                    && dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Pnt, split_pnt_vec[k] ) <= FLT_EPSILON )
                                                                || ( dist( ( *c )->m_ISegVec.back()->m_IPnt[1]->m_Pnt, split_pnt_vec[n] ) <= FLT_EPSILON
                                                                    && dist( ( *c )->m_ISegVec[0]->m_IPnt[0]->m_Pnt, split_pnt_vec[k] ) <= FLT_EPSILON ) )
                                                        {
                                                            // The border curve is also a SubSurface intersection curve and has been split
                                                            ( *c )->m_SSIntersectIndex = ss;
                                                            ( *c )->m_BorderFlag = false;
                                                            break;
                                                        }
                                                    }
                                                    n++; // increase splitpnt index
                                                }
                                                k++; // increase splitpnt index
                                            }
                                        }
                                    }
                                }
                                ls++; // increase seg index
                            }
                            j++; // increase segvec index
                        }
                      }
                    }
                    ss++; // increase subsurface index
                }
                i++; // increase surf index
            }
        }
    }
}

void FeaMeshMgrSingleton::MergeFeaPartSSEdgeOverlap()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    // Check for SubSurface Edges on FeaPart Surfaces. If found, remove the SubSurface intersectionchain and 
    //  allow it to be replaced by the FeaPart intersection curve. 
    vec2d uw_pnt0;
    vec2d uw_pnt1;
    vector < ISegChain* > remove_chain_list;

    for ( size_t i = 0; i < (int)m_SurfVec.size(); i++ )
    {
        for ( size_t j = 0; j < (int)m_SurfVec.size(); j++ )
        {
            Surf* surfA = m_SurfVec[i]; // FeaPart Surface
            Surf* surfB = m_SurfVec[j]; // Skin Surface

            if ( ( surfA->GetCompID() < 0 ) && ( surfB->GetCompID() >= 0 ) && ( i != j ) && ( GetMeshPtr()->m_FeaPartTypeVec[surfA->GetFeaPartIndex()] != vsp::FEA_DOME ) )
            {
                vector < SimpleSubSurface > ss_vec = GetSimpSubSurfs( surfB->GetGeomID(), surfB->GetMainSurfID(), surfB->GetCompID() );

                // The skin patch may be built from more than one piece of the Geom's
                // surface, and the subsurface is drawn in the Geom's parameters, so each
                // piece is clipped and converted on its own.
                vector < UWRegion > regvec = surfB->GetUWRegionsOrWhole();

                // The part surface lies inside its bounding box, so a skin point farther than
                // this from the box cannot pass the distance test below.
                BndBox part_box = surfA->GetBBox();
                part_box.Expand( 2.0 * sqrt( FLT_EPSILON ) );

                // Split SubSurfs
                for ( int ss = 0; ss < (int)ss_vec.size(); ss++ )
                {
                  for ( int ir = 0; ir < (int)regvec.size(); ir++ )
                  {
                    const UWRegion &reg = regvec[ir];

                    // Splitting modifies the subsurface, so each region starts from a copy.
                    SimpleSubSurface ssurf = ss_vec[ss];

                    ssurf.SplitSegsU( reg.m_UMin );
                    ssurf.SplitSegsU( reg.m_UMax );
                    ssurf.SplitSegsW( reg.m_WMin );
                    ssurf.SplitSegsW( reg.m_WMax );

                    vector < vector< SSLineSeg > >& segsvec = ssurf.GetSplitSegs();

                    for ( int k = 0; k < segsvec.size(); k++ )
                    {
                        vector< SSLineSeg >& segs = segsvec[k];
                        bool is_poly = ssurf.GetPolyFlag();

                        // Build Intersection Chains
                        for ( int ls = 0; ls < (int)segs.size(); ls++ )
                        {
                            SSLineSeg l_seg = segs[ls];
                            vec3d lp0, lp1;

                            lp0 = l_seg.GetP0();
                            lp1 = l_seg.GetP1();
                            uw_pnt0 = vec2d( lp0.x(), lp0.y() );
                            uw_pnt1 = vec2d( lp1.x(), lp1.y() );
                            double max_u, max_w, tol;
                            double min_u, min_w;
                            tol = 1e-6;
                            min_u = reg.m_UMin;
                            min_w = reg.m_WMin;
                            max_u = reg.m_UMax;
                            max_w = reg.m_WMax;

                            if ( uw_pnt0[0] < min_u - FLT_EPSILON || uw_pnt0[1] < min_w - FLT_EPSILON || uw_pnt1[0] < min_u - FLT_EPSILON || uw_pnt1[1] < min_w - FLT_EPSILON )
                            {
                                continue; // Skip if either point has a value not on this surface
                            }
                            if ( uw_pnt0[0] > max_u + FLT_EPSILON || uw_pnt0[1] > max_w + FLT_EPSILON || uw_pnt1[0] > max_u + FLT_EPSILON || uw_pnt1[1] > max_w + FLT_EPSILON )
                            {
                                continue; // Skip if either point has a value not on this surface
                            }
                            if ( ( ( std::abs( uw_pnt0[0] - max_u ) < tol && std::abs( uw_pnt1[0] - max_u ) < tol ) ||
                                ( std::abs( uw_pnt0[1] - max_w ) < tol && std::abs( uw_pnt1[1] - max_w ) < tol ) ||
                                 ( std::abs( uw_pnt0[0] - min_u ) < tol && std::abs( uw_pnt1[0] - min_u ) < tol ) ||
                                 ( std::abs( uw_pnt0[1] - min_w ) < tol && std::abs( uw_pnt1[1] - min_w ) < tol ) )
                                 && is_poly )
                            {
                                continue; // Skip if both end points are on the same edge of the surface
                            }

                            // Everything above was in the Geom's parameters.  From here on
                            // the skin patch is asked about its own.
                            uw_pnt0 = vec2d( reg.ToPatchU( uw_pnt0[0] ), reg.ToPatchW( uw_pnt0[1] ) );
                            uw_pnt1 = vec2d( reg.ToPatchU( uw_pnt1[0] ), reg.ToPatchW( uw_pnt1[1] ) );

                            // Project SubSurface edge point on FeaPart surface
                            vec3d skin_pnt0 = surfB->CompPnt( uw_pnt0[0], uw_pnt0[1] );
                            vec3d skin_pnt1 = surfB->CompPnt( uw_pnt1[0], uw_pnt1[1] );

                            if ( !part_box.CheckPnt( skin_pnt0 ) || !part_box.CheckPnt( skin_pnt1 ) )
                            {
                                continue;
                            }

                            double part_U0, part_W0, part_U1, part_W1;
                            surfA->GetSurfCore()->FindNearest( part_U0, part_W0, skin_pnt0 );
                            surfA->GetSurfCore()->FindNearest( part_U1, part_W1, skin_pnt1 );

                            vec3d part_pnt0 = surfA->GetSurfCore()->CompPnt( part_U0, part_W0 );
                            vec3d part_pnt1 = surfA->GetSurfCore()->CompPnt( part_U1, part_W1 );

                            if ( dist_squared( part_pnt0, skin_pnt0 ) <= FLT_EPSILON && dist_squared( part_pnt1, skin_pnt1 ) <= FLT_EPSILON )
                            {
                                list< ISegChain* >::iterator c1, c2;
                                for ( c1 = m_ISegChainList.begin(); c1 != m_ISegChainList.end(); ++c1 )
                                {
                                    if ( ( *c1 )->m_SurfA == ( *c1 )->m_SurfB ) // Indicates SubSurface ISegChain
                                    {
                                        if ( ( dist_squared( part_pnt0, ( *c1 )->m_ISegVec[0]->m_IPnt[0]->m_Pnt ) <= FLT_EPSILON && dist_squared( part_pnt1, ( *c1 )->m_ISegVec.back()->m_IPnt[1]->m_Pnt ) <= FLT_EPSILON ) ||
                                            ( dist_squared( part_pnt0, ( *c1 )->m_ISegVec.back()->m_IPnt[1]->m_Pnt ) <= FLT_EPSILON && dist_squared( part_pnt1, ( *c1 )->m_ISegVec[0]->m_IPnt[0]->m_Pnt ) <= FLT_EPSILON ) )
                                        {
                                            // Check if this ISegChain has already been added to remove_chain_list
                                            if ( std::find( remove_chain_list.begin(), remove_chain_list.end(), ( *c1 ) ) == remove_chain_list.end() )
                                            {
                                                string part = GetMeshPtr()->m_FeaPartNameVec[surfA->GetFeaPartIndex()];
                                                string message = "Merged Intersection Curve: " + part + " and " + ssurf.GetName() + "\n";
                                                addOutputText( message );

                                                remove_chain_list.push_back( *c1 );

                                                // Split FeaPart ISegChain at SubSurface edge points
                                                for ( c2 = m_ISegChainList.begin(); c2 != m_ISegChainList.end(); ++c2 )
                                                {
                                                    if ( ( *c1 ) != ( *c2 ) && ( ( ( *c2 )->m_SurfA == surfA && ( *c2 )->m_SurfB == surfB ) || ( ( *c2 )->m_SurfB == surfA && ( *c2 )->m_SurfA == surfB ) ) )
                                                    {
                                                        vec2d part_UW0 = vec2d( part_U0, part_W0 );
                                                        vec2d part_UW1 = vec2d( part_U1, part_W1 );

                                                        Puw* part_p0 = new Puw( surfA, part_UW0 );
                                                        Puw* skin_p0 = new Puw( surfB, uw_pnt0 );

                                                        Puw* part_p1 = new Puw( surfA, part_UW1 );
                                                        Puw* skin_p1 = new Puw( surfB, uw_pnt1 );

                                                        bool success0 = false;
                                                        bool success1 = false;

                                                        if ( part_p0 )
                                                        {
                                                            success0 = ( *c2 )->AddBorderSplit( part_p0 );
                                                        }
                                                        if ( skin_p0 && !success0 )
                                                        {
                                                            success0 = ( *c2 )->AddBorderSplit( skin_p0 );
                                                        }

                                                        if ( part_p1 )
                                                        {
                                                            success1 = ( *c2 )->AddBorderSplit( part_p1 );
                                                        }
                                                        if ( skin_p1 && !success1 )
                                                        {
                                                            success1 = ( *c2 )->AddBorderSplit( skin_p1 );
                                                        }

                                                        // AddBorderSplit copies the u,w, so the Puws are freed either way.
                                                        delete part_p0;
                                                        delete skin_p0;
                                                        delete part_p1;
                                                        delete skin_p1;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                  }
                }
            }
        }
    }

    // Only keep ISegChains not added to remove_chain_list
    list< ISegChain* >::iterator c;
    list < ISegChain* > old_chain_list = m_ISegChainList;
    m_ISegChainList.clear();

    for ( c = old_chain_list.begin(); c != old_chain_list.end(); ++c )
    {
        if ( std::find( remove_chain_list.begin(), remove_chain_list.end(), ( *c ) ) == remove_chain_list.end() )
        {
            m_ISegChainList.push_back( ( *c ) );
        }
    }
}

void FeaMeshMgrSingleton::RemoveSubSurfFeaTris()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    vector< FeaElement* > newFeaElementVec;
    newFeaElementVec.reserve( GetMeshPtr()->m_FeaElementVec.size() );

    for ( int j = 0; j < GetMeshPtr()->m_FeaElementVec.size(); j++ )
    {
        bool delj = false;

        if ( GetMeshPtr()->m_FeaElementVec[ j ]->GetElementType() == FeaElement::FEA_TRI_3 ||
             GetMeshPtr()->m_FeaElementVec[ j ]->GetElementType() == FeaElement::FEA_TRI_6 ||
             GetMeshPtr()->m_FeaElementVec[ j ]->GetElementType() == FeaElement::FEA_QUAD_4 ||
             GetMeshPtr()->m_FeaElementVec[ j ]->GetElementType() == FeaElement::FEA_QUAD_8 )
        {
            for ( unsigned int i = 0; i < GetMeshPtr()->m_NumFeaSubSurfs; i++ )
            {
                if ( GetMeshPtr()->m_FeaElementVec[ j ]->GetFeaSSIndex() == i )
                {
                    if ( m_SimpleSubSurfaceVec[ i ].m_KeepDelShellElements == vsp::FEA_DELETE )
                    {
                        delj = true;
                        break;
                    }
                }
            }
        }

        if ( delj )
        {
            GetMeshPtr()->m_FeaElementVec[ j ]->DeleteAllNodes();
            delete GetMeshPtr()->m_FeaElementVec[ j ];
        }
        else
        {
            newFeaElementVec.push_back( GetMeshPtr()->m_FeaElementVec[ j ] );
        }
    }

    GetMeshPtr()->m_FeaElementVec = newFeaElementVec;
}

// The point cloud base index of each of element j's nodes, appended to node_base.  An element
// loaded into the cloud has its nodes at elem_node_start[j] on, so each node's own base is the
// one a lookup of its point finds: the nearest point is the node itself or one at the same
// place, which is always in the same group.  An element added after the cloud was built, and
// a node at a point that is not finite, is looked up.
void FeaMeshMgrSingleton::ElementNodeBases( int j, int nelem_loaded, const vector < int > &elem_node_start, PntNodeCloud &pnCloud, vector < int > &node_base )
{
    if ( j < nelem_loaded )
    {
        for ( int n = elem_node_start[j]; n < elem_node_start[j + 1]; n++ )
        {
            const vec3d &p = GetMeshPtr()->m_FeaNodeVec[n]->m_Pnt;
            if ( !std::isfinite( p.x() ) || !std::isfinite( p.y() ) || !std::isfinite( p.z() ) )
            {
                node_base.push_back( pnCloud.LookupPntBase( p ) );
            }
            else
            {
                node_base.push_back( pnCloud.GetNodeBaseIndex( n ) );
            }
        }
    }
    else
    {
        vector< FeaNode* > temp_nVec;
        GetMeshPtr()->m_FeaElementVec[j]->LoadNodes( temp_nVec );
        for ( size_t n = 0; n < temp_nVec.size(); n++ )
        {
            node_base.push_back( pnCloud.LookupPntBase( temp_nVec[n]->m_Pnt ) );
        }
    }
}

void FeaMeshMgrSingleton::TagFeaNodes()
{
    if ( !GetMeshPtr() )
    {
        return;
    }

    // Number of spider points to find for on-body fixed points.
    int nspider = 6;

    //==== Collect All FeaNodes ====//
    GetMeshPtr()->m_FeaNodeVec.clear();

    // Load off body fixed point nodes.
    for ( size_t j = 0; j < GetMeshPtr()->m_FeaOffBodyFixPointNodeVec.size(); j++ )
    {
        GetMeshPtr()->m_FeaNodeVec.push_back( GetMeshPtr()->m_FeaOffBodyFixPointNodeVec[j] );
    }

    // Where each element's nodes start in m_FeaNodeVec, which is also their place in the point cloud.
    int nelem_loaded = (int)GetMeshPtr()->m_FeaElementVec.size();
    vector < int > elem_node_start( nelem_loaded + 1 );
    for ( int i = 0; i < nelem_loaded; i++ )
    {
        elem_node_start[i] = (int)GetMeshPtr()->m_FeaNodeVec.size();
        GetMeshPtr()->m_FeaElementVec[i]->LoadNodes( GetMeshPtr()->m_FeaNodeVec );
    }
    elem_node_start[ nelem_loaded ] = (int)GetMeshPtr()->m_FeaNodeVec.size();

    vector< vec3d > allPntVec;
    allPntVec.reserve( GetMeshPtr()->m_FeaNodeVec.size() );

    for ( int i = 0; i < (int)GetMeshPtr()->m_FeaNodeVec.size(); i++ )
    {
        allPntVec.push_back( GetMeshPtr()->m_FeaNodeVec[i]->m_Pnt );
    }

    PntNodeCloud pnCloud;
    pnCloud.AddPntNodes( allPntVec );

    double tol = PT_MERGE_TOL;
    //==== Use NanoFlann to Find Close Points and Group ====//
    IndexPntNodes( pnCloud, tol, true );

    GetMeshPtr()->m_FeaNodeVecUsed.resize( GetMeshPtr()->m_FeaNodeVec.size() );
    for ( int i = 0; i < (int)GetMeshPtr()->m_FeaNodeVec.size(); i++ )
    {
        GetMeshPtr()->m_FeaNodeVecUsed[i] = pnCloud.UsedNode( i );
    }

    // Mark the point groups that an exported element is built on.  A beam's mid node is not: NASTRAN
    // writes beams as two-node CBARs, so that gridpoint would have no element.  Spider points skip
    // such nodes, and the NASTRAN writer leaves them out.
    vector < bool > &elem_attached = GetMeshPtr()->m_FeaNodeVecElemAttached;
    elem_attached.assign( GetMeshPtr()->m_FeaNodeVec.size(), false );
    for ( int j = 0; j < nelem_loaded; j++ )
    {
        FeaElement* elem = GetMeshPtr()->m_FeaElementVec[j];
        int nattach = (int)elem->m_Corners.size();
        if ( elem->GetElementType() != FeaElement::FEA_BEAM )
        {
            nattach += (int)elem->m_Mids.size();
        }
        for ( int n = elem_node_start[j]; n < elem_node_start[j] + nattach && n < elem_node_start[j + 1]; n++ )
        {
            int ibase = pnCloud.GetNodeBaseIndex( n );
            if ( ibase >= 0 && ibase < (int)elem_attached.size() )
            {
                elem_attached[ ibase ] = true;
            }
        }
    }

    // Count fixed points for additional offset.
    long long int fixptoffset = 0;
    for ( size_t j = 0; j < GetMeshPtr()->m_NumFeaFixPoints; j++ )
    {
        int spidermult = 1;
        if ( GetMeshPtr()->m_FixPntVec[j].m_OnBody )
        {
            spidermult += nspider;
        }

        fixptoffset += spidermult * GetMeshPtr()->m_FixPntVec[j].m_Pnt.size();
    }
    GetMeshPtr()->m_FixPtOffset = fixptoffset;

    //==== Assign Index Numbers to Nodes ====//
    for ( int i = 0; i < (int)GetMeshPtr()->m_FeaNodeVec.size(); i++ )
    {
        GetMeshPtr()->m_FeaNodeVec[i]->m_Tags.clear();
        GetMeshPtr()->m_FeaNodeVec[i]->m_Index = pnCloud.GetNodeUsedIndex( i ) + 1 + fixptoffset;
    }

    // Override index numbers for fixed points.  Also set other fixed point settings and add mass elements.
    long long int ifixpt = 0;
    for ( size_t j = 0; j < GetMeshPtr()->m_NumFeaFixPoints; j++ )
    {
        FixPoint fxpt = GetMeshPtr()->m_FixPntVec[j];
        vector < int > copy_ind( fxpt.m_Pnt.size(), -1 );
        for ( size_t k = 0; k < fxpt.m_Pnt.size(); k++ )
        {
            int ind = pnCloud.LookupPntBase( fxpt.m_Pnt[k] );
            copy_ind[k] = ind;

            // A symmetric copy that lands on the node of an earlier copy (a point on the symmetry plane)
            // shares that node.  Numbering it again would leave the earlier copy's gridpoint unconnected.
            int repeat_of = -1;
            if ( ind >= 0 )
            {
                for ( size_t kk = 0; kk < k; kk++ )
                {
                    if ( copy_ind[kk] == ind )
                    {
                        repeat_of = (int)kk;
                        break;
                    }
                }
            }

            if ( repeat_of >= 0 )
            {
                int shared_index = GetMeshPtr()->m_FixPntVec[ j ].m_NodeIndex[ repeat_of ];
                GetMeshPtr()->m_FixPntVec[ j ].m_NodeIndex[ k ] = shared_index;

                // Keep each copy's mass, so the structure's total is unchanged; both sit on the shared node.
                if ( fxpt.m_PtMassFlag )
                {
                    FeaPointMass *mass = new FeaPointMass;
                    mass->Create( GetMeshPtr()->m_FeaNodeVec[ ind ]->m_Pnt, fxpt.m_PtMass );
                    mass->SetFeaPartIndex( fxpt.m_FeaPartIndex );
                    mass->m_Corners[ 0 ]->m_Index = shared_index;
                    GetMeshPtr()->m_FeaElementVec.push_back( mass );
                }
                continue;
            }

            if ( ind >= 0 )
            {
                // printf("Renumbering fixed point %d to %d\n", (int) (GetMeshPtr()->m_FeaNodeVec[ ind ]->m_Index), (int) (ifixpt + 1) );
                vector < long long int > matches = pnCloud.GetMatches( ind );
                for ( size_t i = 0; i < matches.size(); i++ )
                {
                    // Override index numbers for fixed points.
                    GetMeshPtr()->m_FeaNodeVec[ matches[i] ]->m_Index = ifixpt + 1;

                    GetMeshPtr()->m_FeaNodeVec[ matches[i] ]->AddTag( fxpt.m_FeaPartIndex );
                    GetMeshPtr()->m_FeaNodeVec[ matches[i] ]->m_FixedPointFlag = true;
                }
            }
            else
            {
                printf( "Point not found.\n" );
            }

            // Set fix point node index here.
            GetMeshPtr()->m_FixPntVec[ j ].m_NodeIndex[ k ] = ifixpt + 1;

            // Create mass element if mass flag is true
            if ( fxpt.m_PtMassFlag )
            {
                // The mass sits on the fixed point's gridpoint, which is written at m_Pnt.
                vec3d mass_pnt = fxpt.m_Pnt[ k ];
                if ( ind >= 0 )
                {
                    mass_pnt = GetMeshPtr()->m_FeaNodeVec[ ind ]->m_Pnt;
                }

                FeaPointMass *mass = new FeaPointMass;
                mass->Create( mass_pnt, fxpt.m_PtMass );
                mass->SetFeaPartIndex( fxpt.m_FeaPartIndex );

                mass->m_Corners[ 0 ]->m_Index = ifixpt + 1;

                GetMeshPtr()->m_FeaElementVec.push_back( mass );
            }


            ifixpt++;
        }
    }

    vector < vector < int > > part_elems, ss_elems;
    GetMeshPtr()->IndexElements( part_elems, ss_elems );

    // Tag FeaPart Nodes with FeaPart Index
    for ( unsigned int i = 0; i < GetMeshPtr()->m_NumFeaParts; i++ )
    {
        vector < int > node_base;

        for ( size_t k = 0; k < part_elems[i].size(); k++ )
        {
            int j = part_elems[i][k];
            if ( GetMeshPtr()->m_FeaElementVec[j]->GetFeaPartIndex() == i && GetMeshPtr()->m_FeaElementVec[j]->GetFeaSSIndex() < 0 )
            {
                ElementNodeBases( j, nelem_loaded, elem_node_start, pnCloud, node_base );
            }
        }

        for ( int j = 0; j < (int)node_base.size(); j++ )
        {
            int ind = node_base[j];

            if ( ind >= 0 )
            {
                GetMeshPtr()->m_FeaNodeVec[ ind ]->AddTag( i );
            }
            else
            {
                printf( "Point not found.\n" );
            }
        }
    }

    // Tag FeaSubSurface Nodes with FeaSubSurface Index, beginning at the last FeaPart index (GetMeshPtr()->m_NumFeaParts)
    for ( unsigned int i = 0; i < GetMeshPtr()->m_NumFeaSubSurfs; i++ )
    {
        vector < int > node_base;

        for ( size_t k = 0; k < ss_elems[i].size(); k++ )
        {
            int j = ss_elems[i][k];
            if ( GetMeshPtr()->m_FeaElementVec[j]->GetFeaSSIndex() == i )
            {
                ElementNodeBases( j, nelem_loaded, elem_node_start, pnCloud, node_base );
            }
        }

        for ( int j = 0; j < (int)node_base.size(); j++ )
        {
            int ind = node_base[j];

            if ( ind >= 0 )
            {
                GetMeshPtr()->m_FeaNodeVec[ ind ]->AddTag( i + GetMeshPtr()->m_NumFeaParts );
            }
            else
            {
                printf( "Point not found.\n" );
            }
        }
    }

    // Find 'spider' points
    // Needs to be after tags are applied for classification.
    for ( size_t j = 0; j < GetMeshPtr()->m_NumFeaFixPoints; j++ )
    {
        FixPoint fxpt = GetMeshPtr()->m_FixPntVec[j];
        if ( fxpt.m_OnBody )
        {
            for ( size_t k = 0; k < fxpt.m_Pnt.size(); k++ )
            {
                int ind = pnCloud.LookupPntBase( fxpt.m_Pnt[k] );

                // Find nearest N points.
                // N is over-sized to deal with duplicates.
                vector < long long int > results_vec;
                pnCloud.LookupPntBase( fxpt.m_Pnt[k], 6*6*6, results_vec );

                // Eliminate duplicates
                // Points are in distance order
                vector_remove_duplicates_preserve_order( results_vec );

                // Remove center point.
                vector_remove_val( results_vec, (long long int ) ind );

                // Filter to only used points on parent point
                vector < long long int > keep_vec;
                for ( int i = 0; i < (int)results_vec.size(); i++ )
                {
                    int ires = results_vec[i];
                    // Skip a beam's mid node (no element in NASTRAN) and another fixed point's node
                    // (that would tie two joints together and write its gridpoint twice).
                    if (  GetMeshPtr()->m_FeaNodeVecUsed[ ires ] &&
                          elem_attached[ ires ] &&
                          !GetMeshPtr()->m_FeaNodeVec[ ires ]->m_FixedPointFlag &&
                          GetMeshPtr()->m_FeaNodeVec[ ires ]->HasTag( fxpt.m_FeaParentPartIndex ) )
                    {
                        keep_vec.push_back( ires );
                    }
                }
                results_vec = keep_vec;

                // Trim to the nspider nearest points
                if ( (int)results_vec.size() > nspider )
                {
                    results_vec.resize( nspider );
                }

                // Store spider points.
                GetMeshPtr()->m_FixPntVec[ j ].m_SpiderIndex[ k ] = results_vec;

                // Renumber spider nodes
                for ( int i = 0; i < results_vec.size(); i++ )
                {
                    int ires = results_vec[i];
                    if ( GetMeshPtr()->m_FeaNodeVec[ ires ]->m_Index > fixptoffset )
                    {
                        // printf("Renumbering spider point %d to %d\n", (int) (GetMeshPtr()->m_FeaNodeVec[ ires ]->m_Index), (int) (ifixpt + 1) );

                        vector < long long int > matches = pnCloud.GetMatches( ires );
                        for ( size_t imatch = 0; imatch < matches.size(); imatch++ )
                        {
                            // Override index numbers for spider points.
                            GetMeshPtr()->m_FeaNodeVec[ matches[imatch] ]->m_Index = ifixpt + 1;
                        }
                        ifixpt++;
                    }
                }
            }
        }
    }

    // Apply BC's to nodes.
    for ( unsigned int i = 0; i < GetMeshPtr()->m_BCVec.size(); i++ )
    {
        for ( unsigned int j = 0; j < (int)GetMeshPtr()->m_FeaNodeVec.size(); j++ )
        {
            if ( GetMeshPtr()->m_FeaNodeVecUsed[ j ] )
            {
                GetMeshPtr()->m_BCVec[i].ApplyTo( GetMeshPtr()->m_FeaNodeVec[j] );
            }
        }
    }

    long long int maxid = 0;
    for ( int i = 0; i < (int)GetMeshPtr()->m_FeaNodeVec.size(); i++ )
    {
        if ( GetMeshPtr()->m_FeaNodeVecUsed[ i ] )
        {
            maxid = std::max( maxid, GetMeshPtr()->m_FeaNodeVec[ i ]->m_Index );
        }
    }
    GetMeshPtr()->m_NumNodes = maxid;
}

void FeaMeshMgrSingleton::ApplyLocalHardpoints()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );
    FeaMesh* mesh = GetMeshPtr();
    if ( !fea_struct || !mesh )
    {
        return;
    }

    vector < FeaPart* > parts = fea_struct->GetFeaPartVec();

    bool any = false;
    for ( const FixPoint &fxpt : mesh->m_FixPntVec )
    {
        FeaFixPoint* fp = ( fxpt.m_FeaPartIndex >= 0 && fxpt.m_FeaPartIndex < (int)parts.size() ) ? dynamic_cast < FeaFixPoint* > ( parts[ fxpt.m_FeaPartIndex ] ) : nullptr;
        any = any || ( fp && fp->m_HardptFlag() );
    }
    if ( !any )
    {
        return;
    }

    // Shell elements around each node.
    std::unordered_map < long long int, vector < int > > node_elems;
    vector < vec3d > centers( mesh->m_FeaElementVec.size() );
    vector < bool > shell( mesh->m_FeaElementVec.size(), false );
    for ( size_t j = 0; j < mesh->m_FeaElementVec.size(); j++ )
    {
        FeaElement* elem = mesh->m_FeaElementVec[j];
        if ( !elem || elem->GetElementType() == FeaElement::FEA_BEAM || elem->GetElementType() == FeaElement::FEA_POINT_MASS || elem->m_Corners.empty() )
        {
            continue;
        }
        shell[j] = true;
        vec3d c;
        for ( FeaNode* n : elem->m_Corners )
        {
            c = c + n->m_Pnt;
            node_elems[ n->m_Index ].push_back( (int)j );
        }
        centers[j] = c / (double)elem->m_Corners.size();
    }

    vector < int > owner( mesh->m_FeaElementVec.size(), -1 );   // Hardpoint that claimed each element; the first wins.
    vector < SimpleSubSurface > hardpts;
    vector < string > prop_ids = GetSimplePropertyIDVec();

    for ( const FixPoint &fxpt : mesh->m_FixPntVec )
    {
        FeaFixPoint* fp = ( fxpt.m_FeaPartIndex >= 0 && fxpt.m_FeaPartIndex < (int)parts.size() ) ? dynamic_cast < FeaFixPoint* > ( parts[ fxpt.m_FeaPartIndex ] ) : nullptr;
        if ( !fp || !fp->m_HardptFlag() )
        {
            continue;
        }

        string name = fp->GetName();
        if ( !fxpt.m_OnBody )
        {
            addOutputText( "Warning: fixed point " + name + " is not on the body, so it has no local hardpoint.\n" );
            continue;
        }

        FeaProperty* prop = StructureMgr.GetFeaProperty( fp->m_HardptPropertyID );
        if ( !prop || prop->m_FeaPropertyType() != vsp::FEA_SHELL || !vector_contains_val( prop_ids, fp->m_HardptPropertyID ) )
        {
            addOutputText( "Warning: fixed point " + name + " has no shell property for its local hardpoint.  Hardpoint skipped.\n" );
            continue;
        }

        // Walk out from every copy of the point.
        std::set < int > found;
        double r = fp->m_HardptRadius() * mesh->m_LenScale;
        for ( size_t k = 0; k < fxpt.m_NodeIndex.size(); k++ )
        {
            if ( fxpt.m_NodeIndex[k] < 0 || fxpt.IsRepeatedCopy( k ) )
            {
                continue;
            }
            vector < long long int > frontier( 1, fxpt.m_NodeIndex[k] );
            std::set < long long int > seen( frontier.begin(), frontier.end() );
            int ring = 0;
            while ( !frontier.empty() )
            {
                if ( fp->m_HardptSizeMode() == vsp::FEA_HARDPT_RINGS && ring >= fp->m_HardptRings() )
                {
                    break;
                }
                vector < long long int > next;
                for ( long long int n : frontier )
                {
                    auto it = node_elems.find( n );
                    if ( it == node_elems.end() )
                    {
                        continue;
                    }
                    for ( int ie : it->second )
                    {
                        if ( found.count( ie ) )
                        {
                            continue;
                        }
                        // By radius the elements at the point always join, so a small radius still gives one ring.
                        if ( fp->m_HardptSizeMode() == vsp::FEA_HARDPT_RADIUS && ring > 0 && dist( centers[ ie ], fxpt.m_Pnt[k] ) > r )
                        {
                            continue;
                        }
                        found.insert( ie );
                        for ( FeaNode* nd : mesh->m_FeaElementVec[ ie ]->m_Corners )
                        {
                            if ( seen.insert( nd->m_Index ).second )
                            {
                                next.push_back( nd->m_Index );
                            }
                        }
                    }
                }
                frontier = next;
                ring++;
            }
        }

        int ih = (int)hardpts.size();
        int nclaimed = 0;
        int maxsurf = 0;
        for ( int ie : found )
        {
            if ( owner[ ie ] < 0 )
            {
                owner[ ie ] = ih;
                nclaimed++;
                maxsurf = std::max( maxsurf, mesh->m_FeaElementVec[ ie ]->GetFeaPartSurfNum() + 1 );
            }
        }
        if ( nclaimed == 0 )
        {
            addOutputText( "Warning: local hardpoint of fixed point " + name + " has no shell elements of its own.  Hardpoint skipped.\n" );
            continue;
        }

        // The orientation of the point's parent part, for CalculiX's sections.
        vector < vec3d > ovec( maxsurf, vec3d( 1, 0, 0 ) );
        int ipar = fxpt.m_FeaParentPartIndex;
        for ( int is = 0; is < maxsurf; is++ )
        {
            if ( ipar >= 0 && ipar < (int)mesh->m_PartSurfOrientation.size() && is < (int)mesh->m_PartSurfOrientation[ ipar ].size() )
            {
                ovec[ is ] = mesh->m_PartSurfOrientation[ ipar ][ is ];
            }
        }

        SimpleSubSurface ss;
        ss.SetAsHardpoint( name + "_Hardpoint", fp->m_HardptPropertyID, prop_ids, ovec );
        hardpts.push_back( ss );
        addOutputText( "Local hardpoint " + name + ": " + std::to_string( nclaimed ) + " shell elements.\n" );
    }

    // Each claimed element joins its hardpoint's sub-surface, after the structure's own sub-surfaces.
    int ss0 = mesh->m_NumFeaSubSurfs;
    vector < int > used( hardpts.size(), 0 );
    for ( size_t j = 0; j < owner.size(); j++ )
    {
        if ( owner[j] >= 0 )
        {
            used[ owner[j] ]++;
        }
    }
    vector < int > newindex( hardpts.size(), -1 );
    for ( size_t h = 0; h < hardpts.size(); h++ )
    {
        if ( !used[h] )
        {
            continue;
        }
        newindex[h] = mesh->m_NumFeaSubSurfs++;
        mesh->m_SimpleSubSurfaceVec.push_back( hardpts[h] );
        m_SimpleSubSurfaceVec.push_back( hardpts[h] );
        mesh->m_FeaSubSurfNumChainsVec.push_back( 0 );

        mesh->m_DrawBrowserNameVec.push_back( mesh->m_StructName + ":  " + hardpts[h].GetName() );
        mesh->m_DrawBrowserPartIndexVec.push_back( mesh->m_NumFeaParts + newindex[h] );
        mesh->m_DrawElementFlagVec.push_back( true );
        mesh->m_DrawCapFlagVec.push_back( false );
    }
    for ( size_t j = 0; j < owner.size(); j++ )
    {
        if ( owner[j] >= 0 && newindex[ owner[j] ] >= ss0 )
        {
            mesh->m_FeaElementVec[j]->SetFeaSSIndex( newindex[ owner[j] ] );
        }
    }
}

void FeaMeshMgrSingleton::TransferDrawObjData()
{
    FeaStructure* fea_struct = StructureMgr.GetFeaStruct( m_FeaStructID );

    if ( fea_struct && GetMeshPtr() )
    {
        // FeaParts:
        for ( unsigned int i = 0; i < GetMeshPtr()->m_NumFeaParts; i++ )
        {
            string name = GetMeshPtr()->m_StructName + ":  " + GetMeshPtr()->m_FeaPartNameVec[i];

            if ( GetMeshPtr()->m_FeaPartKeepDelShellElementsVec[i] == vsp::FEA_KEEP )
            {
                GetMeshPtr()->m_DrawBrowserNameVec.push_back( name );
                GetMeshPtr()->m_DrawBrowserPartIndexVec.push_back( i );
            }

            GetMeshPtr()->m_FixPointFeaPartFlagVec.push_back( GetMeshPtr()->m_FeaPartTypeVec[i] == vsp::FEA_FIX_POINT );

            GetMeshPtr()->m_DrawElementFlagVec.push_back( true );

            if ( GetMeshPtr()->m_FeaPartCreateBeamElementsVec[i] )
            {
                name += "_CAP";
                GetMeshPtr()->m_DrawBrowserNameVec.push_back( name );
                GetMeshPtr()->m_DrawBrowserPartIndexVec.push_back( i );
                GetMeshPtr()->m_DrawCapFlagVec.push_back( true );
            }
            else
            {
                GetMeshPtr()->m_DrawCapFlagVec.push_back( false );
            }
        }

        // FeaSubSurfaces:
        for ( unsigned int i = 0; i < GetMeshPtr()->m_NumFeaSubSurfs; i++ )
        {
            string name = GetMeshPtr()->m_StructName + ":  " + m_SimpleSubSurfaceVec[i].GetName();

            if ( m_SimpleSubSurfaceVec[i].m_TestType != vsp::NONE && m_SimpleSubSurfaceVec[i].m_KeepDelShellElements == vsp::FEA_KEEP )
            {
                GetMeshPtr()->m_DrawBrowserNameVec.push_back( name );
                GetMeshPtr()->m_DrawBrowserPartIndexVec.push_back( GetMeshPtr()->m_NumFeaParts + i );
            }

            GetMeshPtr()->m_DrawElementFlagVec.push_back( true );

            if ( m_SimpleSubSurfaceVec[i].m_CreateBeamElements )
            {
                name += "_CAP";
                GetMeshPtr()->m_DrawBrowserNameVec.push_back( name );
                GetMeshPtr()->m_DrawBrowserPartIndexVec.push_back( GetMeshPtr()->m_NumFeaParts + i );
                GetMeshPtr()->m_DrawCapFlagVec.push_back( true );
            }
            else
            {
                GetMeshPtr()->m_DrawCapFlagVec.push_back( false );
            }
        }
    }
}

void FeaMeshMgrSingleton::UpdateDrawObjs()
{
    SurfaceIntersectionSingleton::UpdateDrawObjs();

    if ( GetMeshPtr() )
    {
        GetMeshPtr()->UpdateDrawObjs();
    }
}

void FeaMeshMgrSingleton::LoadDrawObjs( vector< DrawObj* > & draw_obj_vec )
{
    if ( !GetFeaMeshInProgress() )
    {
        if ( m_IntersectComplete )
        {
            SurfaceIntersectionSingleton::LoadDrawObjs( draw_obj_vec );
        }

        if ( GetMeshPtr() )
        {
            GetMeshPtr()->LoadDrawObjs( draw_obj_vec, GetMeshPtr()->GetStructSettingsPtr() );
        }
    }
}

void FeaMeshMgrSingleton::UpdateDisplaySettings()
{
    if ( GetMeshPtr() )
    {
        GetMeshPtr()->UpdateDisplaySettings();
    }
}

void FeaMeshMgrSingleton::UpdateAssemblyDisplaySettings( const string &assembly_id )
{
    FeaAssembly* fea_assembly = StructureMgr.GetFeaAssembly( assembly_id );

    if ( fea_assembly )
    {
        m_AssemblySettings.m_DrawAsMeshFlag = fea_assembly->m_AssemblySettings.m_DrawAsMeshFlag.Get();
        m_AssemblySettings.m_DrawMeshFlag = fea_assembly->m_AssemblySettings.m_DrawMeshFlag.Get();
        m_AssemblySettings.m_ColorFacesFlag = fea_assembly->m_AssemblySettings.m_ColorFacesFlag.Get();
        m_AssemblySettings.m_ColorTagReason = fea_assembly->m_AssemblySettings.m_ColorTagReason.Get();

        m_AssemblySettings.m_DrawNodesFlag = fea_assembly->m_AssemblySettings.m_DrawNodesFlag.Get();
        m_AssemblySettings.m_DrawBCNodesFlag = fea_assembly->m_AssemblySettings.m_DrawBCNodesFlag.Get();
        m_AssemblySettings.m_DrawElementOrientVecFlag = fea_assembly->m_AssemblySettings.m_DrawElementOrientVecFlag.Get();
        m_AssemblySettings.m_DrawConnElemFlag = fea_assembly->m_AssemblySettings.m_DrawConnElemFlag.Get();
    }
}

static void RegisterFeaMeshAnalysis()
{
    FeaMeshMgr.RegisterAnalysis();
}

static AnalysisRegistrar g_FeaMeshRegistrar( RegisterFeaMeshAnalysis );

void FeaMeshMgrSingleton::RegisterAnalysis()
{
    if (!AnalysisMgr.FindAnalysis( "FeaMeshAnalysis" ))
    {
        FeaMeshAnalysis* sia = new FeaMeshAnalysis();

        if ( sia && !AnalysisMgr.RegisterAnalysis( sia ) )
        {
            delete sia;
        }
    }

    if ( !AnalysisMgr.FindAnalysis( "FeaMeshExport" ) )
    {
        FeaMeshExportAnalysis* fea_export = new FeaMeshExportAnalysis();

        if ( fea_export && !AnalysisMgr.RegisterAnalysis( fea_export ) )
        {
            delete fea_export;
        }
    }
}

Surf* FeaMeshMgrSingleton::GetFeaSurf( int FeaPartID, int surf_num )
{
    for ( int i = 0; i < m_SurfVec.size(); i++ )
    {
        if ( m_SurfVec[i]->GetFeaPartIndex() == FeaPartID && m_SurfVec[i]->GetFeaPartSurfNum() == surf_num )
        {
            return m_SurfVec[i];
        }
    }
    return nullptr;
}

void FeaMeshMgrSingleton::MeshUnMeshed( const vector < string > & idvec )
{
    addOutputText( "CLEAR_TERMINAL" );
    for ( int i = 0; i < idvec.size(); i++ )
    {
        SetFeaMeshStructID( idvec[i] );

        if ( GetMeshPtr() )
        {
            if ( !GetMeshPtr()->m_MeshReady )
            {
                GenerateFeaMesh();

                // Trigger screen update after each mesh generation.
                MessageMgr::getInstance().Send( "ScreenMgr", "UpdateAllScreens" );
            }
        }
    }
}

void FeaMeshMgrSingleton::CleanupMeshes( const vector < string > & idvec )
{
    for ( int i = 0; i < idvec.size(); i++ )
    {
        FeaMesh* mesh = GetMeshPtr( idvec[i] );
        if ( mesh )
        {
            mesh->Cleanup();
        }
    }
}

void FeaMeshMgrSingleton::ExportAssemblyMesh( const string &assembly_id )
{
    FeaAssembly* fea_assembly = StructureMgr.GetFeaAssembly( assembly_id );

    if ( !fea_assembly )
    {
        return;
    }

    vector < string > idvec = fea_assembly->m_StructIDVec;

    m_AssemblySettings.CopyPostOpFrom( &(fea_assembly->m_AssemblySettings) );

    addOutputText( "Exporting Assembly Mesh.\n" );

    // Transfer common property and material data to FeaMeshMgr.
    TransferPropMatData();

    for ( int i = 0; i < idvec.size(); i++ )
    {
        FeaMesh* mesh = GetMeshPtr( idvec[i] );
        if ( mesh && !IndexAndCheckPropMat( mesh ) )
        {
            return;
        }
    }

    // Compute and store offsets.
    int noffset = 0;
    int eoffset = 0;

    int connoffset = 0;

    FeaCount feacount;
    string mass_unit;

    for ( int i = 0; i < idvec.size(); i++ )
    {
        FeaMesh* mesh = GetMeshPtr( idvec[i] );
        if ( mesh )
        {
            FeaStructure* fea_struct = StructureMgr.GetFeaStruct( idvec[i] );

            if ( fea_struct )
            {
                // Store in Parm.
                fea_struct->GetStructSettingsPtr()->m_NodeOffset.Set( noffset );
            }

            feacount.m_NumNodes += mesh->m_NumNodes;
            feacount.m_NumEls += mesh->m_NumEls;
            feacount.m_NumTris += mesh->m_NumTris;
            feacount.m_NumQuads += mesh->m_NumQuads;
            feacount.m_NumBeams += mesh->m_NumBeams;

            mass_unit = mesh->m_MassUnit;

            int maxn = noffset + mesh->m_NumNodes;

            // Round up at magnitude of number.  Consider ceil2scale( n, 1000 ); instead.
            // eoffset = magroundup( maxn );
            eoffset = ceil2scale( maxn, 1000 );

            if ( fea_struct )
            {
                // Store in Parm.
                fea_struct->GetStructSettingsPtr()->m_ElementOffset.Set( eoffset );

                // Transfer to mesh.
                mesh->m_StructSettings.CopyPostOpFrom( fea_struct->GetStructSettingsPtr() );
            }

            int maxe = eoffset + mesh->m_NumEls + feacount.m_NumBeams;
            // noffset = magroundup( maxe );
            noffset = ceil2scale( maxe, 1000 );
        }
    }
    connoffset = noffset;

    BuildConnectionPlan( fea_assembly, connoffset );

    // Each file's bar counts about the structures' nodes and elements, or their elements for STL.
    int nitem = ( int )( feacount.m_NumNodes + feacount.m_NumEls );

    if ( m_AssemblySettings.GetExportFileFlag( vsp::FEA_CALCULIX_FILE_NAME ) )
    {
        WriteFileStage( "Write Calculix", nitem, [&]() { WriteAssemblyCalculix( assembly_id, feacount ); } );
    }

    if ( m_AssemblySettings.GetExportFileFlag( vsp::FEA_NASTRAN_FILE_NAME ) )
    {
        WriteFileStage( "Write NASTRAN", nitem, [&]() { WriteAssemblyNASTRAN( assembly_id, feacount, connoffset ); } );
    }

    if ( m_AssemblySettings.GetExportFileFlag( vsp::FEA_STL_FILE_NAME ) )
    {
        WriteFileStage( "Write STL", ( int )feacount.m_NumEls, [&]() { WriteAssemblySTL( assembly_id ); } );
    }

    if ( m_AssemblySettings.GetExportFileFlag( vsp::FEA_GMSH_FILE_NAME ) )
    {
        WriteFileStage( "Write GMSH", nitem, [&]() { WriteAssemblyGmsh( assembly_id ); } );
    }

    if ( m_AssemblySettings.GetExportFileFlag( vsp::FEA_MASS_FILE_NAME ) )
    {
        double assy_mass = ComputeWriteAssemblyMass( assembly_id );
        char str[256];
        snprintf( str, sizeof( str ), "Total Assembly Mass = %12.4g %s\n", assy_mass, mass_unit.c_str() );
        FeaMeshMgr.addOutputText( str );
    }
}

void FeaMeshMgrSingleton::WriteAssemblyCalculix( const string &assembly_id, const FeaCount &feacount )
{
    string fn = m_AssemblySettings.GetExportFileName( vsp::FEA_CALCULIX_FILE_NAME );
    FILE* fp = fopen( fn.c_str(), "w" );

    if ( fp )
    {
        WriteAssemblyCalculix( fp, assembly_id, feacount );
        fclose( fp );
    }
}

void FeaMeshMgrSingleton::WriteAssemblyCalculix( FILE* fp, const string &assembly_id, const FeaCount &feacount  )
{
    FeaAssembly* fea_assembly = StructureMgr.GetFeaAssembly( assembly_id );

    if ( !fea_assembly )
    {
        return;
    }

    FeaMeshMgr.ResetPropMatUse();

    vector < string > & idvec = fea_assembly->m_StructIDVec;

    if ( fp )
    {
        fprintf( fp, "** Calculix assembly data file generated from %s\n", VSPVERSION4 );
        fprintf( fp, "\n" );
        fprintf( fp, "** Num_Structures:  %d\n", (int)idvec.size() );
        fprintf( fp, "** Num_Nodes:       %llu\n", feacount.m_NumNodes );
        fprintf( fp, "** Num_Els:         %llu\n", feacount.m_NumEls );
        fprintf( fp, "** Num_Tris:        %llu\n", feacount.m_NumTris );
        fprintf( fp, "** Num_Quads:       %llu\n", feacount.m_NumQuads );
        fprintf( fp, "** Num_Beams:       %llu\n", feacount.m_NumBeams );
        fprintf( fp, "** Num_Connections: %d\n", (int)fea_assembly->m_ConnectionVec.size() );
        fprintf( fp, "\n" );

        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteCalculixHeader( fp );
            }
        }

        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteCalculixNodes( fp );
            }
        }

        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteCalculixElements( fp );
            }
        }

        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteCalculixBCs( fp );
            }
        }

        WriteConnectionPlanCalculix( fp, fea_assembly );

        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteCalculixProperties( fp );
            }
        }

        WriteCalculixMaterials( fp );
    }
}

void FeaMeshMgrSingleton::WriteAssemblyGmsh( const string &assembly_id )
{
    string fn = m_AssemblySettings.GetExportFileName( vsp::FEA_GMSH_FILE_NAME );
    FILE* fp = fopen( fn.c_str(), "w" );

    if ( fp )
    {
        WriteAssemblyGmsh( fp, assembly_id );
        fclose( fp );
    }
}

void FeaMeshMgrSingleton::WriteAssemblyGmsh( FILE* fp, const string &assembly_id )
{
    FeaAssembly* fea_assembly = StructureMgr.GetFeaAssembly( assembly_id );

    if ( !fea_assembly )
    {
        return;
    }

    vector < string > & idvec = fea_assembly->m_StructIDVec;

    if ( fp )
    {
        FeaMesh::WriteGmshHeader( fp );

        fprintf( fp, "$PhysicalNames\n" );
        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteGmshNames( fp );
            }
        }
        fprintf( fp, "$EndPhysicalNames\n" );


        // Count FeaNodes
        int node_count = 0;
        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                for ( unsigned int j = 0; j < (int)mesh->m_FeaNodeVec.size(); j++ )
                {
                    if ( mesh->m_FeaNodeVecUsed[ j ] )
                    {
                        node_count++;
                    }
                }
            }
        }

        //==== Write Nodes ====//
        fprintf( fp, "$Nodes\n" );
        fprintf( fp, "%u\n", node_count );
        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteGmshNodes( fp );
            }
        }
        fprintf( fp, "$EndNodes\n" );


        //==== Write FeaElements ====//
        fprintf( fp, "$Elements\n" );

        int ele_cnt = 0;
        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                ele_cnt += mesh->m_FeaElementVec.size();
            }
        }
        fprintf( fp, "%d\n", ele_cnt );

        ele_cnt = 1;
        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteGmshElements( fp, ele_cnt );
            }
        }
        fprintf( fp, "$EndElements\n" );
    }
}

void FeaMeshMgrSingleton::WriteAssemblySTL( const string &assembly_id )
{
    string fn = m_AssemblySettings.GetExportFileName( vsp::FEA_STL_FILE_NAME );
    FILE* fp = fopen( fn.c_str(), "w" );

    if ( fp )
    {
        WriteAssemblySTL( fp, assembly_id );
        fclose( fp );
    }
}

void FeaMeshMgrSingleton::WriteAssemblySTL( FILE* fp, const string &assembly_id )
{
    FeaAssembly* fea_assembly = StructureMgr.GetFeaAssembly( assembly_id );

    if ( !fea_assembly )
    {
        return;
    }

    vector < string > & idvec = fea_assembly->m_StructIDVec;

    if ( fp )
    {
        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteSTL( fp );
            }
        }
    }
}

double FeaMeshMgrSingleton::ComputeWriteAssemblyMass( const string &assembly_id )
{
    double assy_mass = 0;

    string fn = m_AssemblySettings.GetExportFileName( vsp::FEA_MASS_FILE_NAME );
    FILE* fp = fopen( fn.c_str(), "w" );

    if ( fp )
    {
        assy_mass = ComputeWriteAssemblyMass( fp, assembly_id );
        fclose( fp );
    }
    return assy_mass;
}

double FeaMeshMgrSingleton::ComputeWriteAssemblyMass( FILE* fp, const string &assembly_id )
{
    double assy_mass = 0;
    FeaAssembly* fea_assembly = StructureMgr.GetFeaAssembly( assembly_id );

    if ( !fea_assembly )
    {
        return assy_mass;
    }

    vector < string > & idvec = fea_assembly->m_StructIDVec;

    if ( fp )
    {
        string mass_units;
        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->ComputeWriteMass( fp );
                assy_mass += mesh->m_TotalMass;
                mass_units = mesh->m_MassUnit;
            }
        }

        fprintf( fp, "\n" );
        fprintf( fp, "Assembly_Name       Total_Mass\n" );
        fprintf( fp, "%-20s% -12.4g %s\n", fea_assembly->GetName().c_str(), assy_mass, mass_units.c_str() );

    }

    return assy_mass;
}

void FeaMeshMgrSingleton::WriteCalculixMaterials( FILE* fp )
{
    if ( fp )
    {
        //==== Materials ====//
        fprintf( fp, "\n" );
        fprintf( fp, "** Materials\n" );
        for ( unsigned int i = 0; i < m_SimpleMaterialVec.size(); i++ )
        {
            m_SimpleMaterialVec[i].WriteCalculix( fp, i );

            if ( m_SimpleMaterialVec[i].m_Used && m_SimpleMaterialVec[i].m_FeaMaterialType == vsp::FEA_LAMINATE )
            {
                addOutputText( "Warning: laminate '" + m_SimpleMaterialVec[i].GetName() + "' written to CalculiX as one averaged "
                               "material.  Its bending and transverse shear stiffness are not those of the layers.\n" );
            }
        }
    }
}

void FeaMeshMgrSingleton::WriteAssemblyNASTRAN( const string &assembly_id, const FeaCount &feacount, long long int connoffset )
{
    string dat_fn = m_AssemblySettings.GetExportFileName( vsp::FEA_NASTRAN_FILE_NAME );

    string bdf_fn = dat_fn;
    int pos = bdf_fn.find( ".dat" );
    if ( pos >= 0 )
    {
        bdf_fn.erase( pos, bdf_fn.length() - 1 );
    }
    bdf_fn.append( ".bdf" );

    FILE* dat_fp = fopen( dat_fn.c_str(), "w" );

    // Create temporary file to store NASTRAN bulk data. Case control information (SETs) will be
    //  defined in the *_NASTRAN.dat file prior to the bulk data (elements, gridpoints, etc.)
    FILE* bdf_fp = std::tmpfile();

    FILE* bdf_header_fp = fopen( bdf_fn.c_str(), "w" );

    if ( dat_fp && bdf_header_fp && bdf_fp )
    {
        FILE* nkey_fp = nullptr;
        if ( m_AssemblySettings.GetExportFileFlag( vsp::FEA_NKEY_FILE_NAME ) )
        {
            string nkey_fname = m_AssemblySettings.GetExportFileName( vsp::FEA_NKEY_FILE_NAME );
            nkey_fp = fopen( nkey_fname.c_str(), "w" ); // Open *_NASTRAN.nkey
            if ( nkey_fp )
            {
                fprintf( nkey_fp, "$ NASTRAN Tag Key File Generated from %s\n", VSPVERSION4 );
                fprintf( nkey_fp, "%s\n\n", nkey_fname.c_str() );
            }
        }

        WriteAssemblyNASTRAN( dat_fp, bdf_header_fp, bdf_fp, nkey_fp, assembly_id, feacount, connoffset );

        CloseNASTRAN( dat_fp, bdf_header_fp, bdf_fp, nkey_fp );
    }
}

void FeaMeshMgrSingleton::WriteAssemblyNASTRAN( FILE *dat_fp, FILE *bdf_header_fp, FILE *bdf_fp, FILE *nkey_fp, const string &assembly_id, const FeaCount &feacount, long long int connoffset )
{
    FeaAssembly* fea_assembly = StructureMgr.GetFeaAssembly( assembly_id );

    if ( !fea_assembly )
    {
        return;
    }

    FeaMeshMgr.ResetPropMatUse();

    vector < string > & idvec = fea_assembly->m_StructIDVec;

    if ( dat_fp )
    {
        fprintf( dat_fp, "$ NASTRAN assembly data file generated from %s\n", VSPVERSION4 );
        fprintf( dat_fp, "\n" );
        fprintf( dat_fp, "$ Num_Structures:     %d\n", (int)idvec.size() );
        fprintf( dat_fp, "$ Num_Nodes:          %llu\n", feacount.m_NumNodes );
        fprintf( dat_fp, "$ Num_Els:            %llu\n", feacount.m_NumEls );
        fprintf( dat_fp, "$ Num_Tris:           %llu\n", feacount.m_NumTris );
        fprintf( dat_fp, "$ Num_Quads:          %llu\n", feacount.m_NumQuads );
        fprintf( dat_fp, "$ Num_Beams:          %llu\n", feacount.m_NumBeams );
        fprintf( dat_fp, "$ Num_Connections:    %d\n", (int)fea_assembly->m_ConnectionVec.size() );
        fprintf( dat_fp, "$ Connection_Offset:  %llu\n", connoffset );
        fprintf( dat_fp, "\n" );

        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteNASTRANHeader( dat_fp );
            }
        }

        // Write bulk data to temp file
        fprintf(bdf_header_fp, "$EXECUTIVE CONTROL DECK\n");
        fprintf(bdf_header_fp, "ID TEMP\n");
        fprintf(bdf_header_fp, "SOL 1\n");
        fprintf(bdf_header_fp, "CEND\n");
        fprintf(bdf_header_fp, "$CASE CONTROL DECK\n");
        // PRINT only — PLOT is not used by NX/MSC Nastran post-processing (OP2 via PARAM,POST).
        fprintf(bdf_header_fp, "DISPLACEMENT(PRINT) = ALL\n");
        fprintf(bdf_header_fp, "ECHO = UNSORT\n");
        fprintf(bdf_header_fp, "ELDATA(5,PRINT) = ALL\n");
        fprintf(bdf_header_fp, "FORCE(PRINT) = ALL\n");
        fprintf(bdf_header_fp, "GPFORCE = ALL\n");
        fprintf(bdf_header_fp, "MPCFORCES(PRINT) = ALL\n");
        fprintf(bdf_header_fp, "OLOAD(PRINT) = ALL\n");
        fprintf(bdf_header_fp, "SPC = 1\n");
        fprintf(bdf_header_fp, "SPCFORCES(PRINT) = ALL\n");
        fprintf(bdf_header_fp, "STRESS(PRINT) = ALL\n");
        fprintf(bdf_header_fp, "STRAIN(PRINT) = ALL\n");
        fprintf(bdf_header_fp, "SUBTITLE = TEMP\n");
        fprintf(bdf_header_fp, "TITLE = TEMP LOAD CASES\n");
        fprintf(bdf_header_fp, "SUBCASE 1\n");
        fprintf(bdf_header_fp, "    LABEL = TEMPSUB\n");
        fprintf(bdf_header_fp, "    LOAD = 1\n");
        fprintf(bdf_header_fp, "BEGIN BULK\n");
        // Request binary OP2 output for post-processors (Mystran, etc.).
        fprintf(bdf_header_fp, "PARAM,POST,-1\n");

        int set_cnt = 1;

        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteNASTRANSPC1( bdf_fp );
            }
        }


        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteNASTRANNodes( dat_fp, bdf_fp, nkey_fp, set_cnt );
            }
        }

        for ( int i = 0; i < idvec.size(); i++ )
        {
            FeaMesh* mesh = GetMeshPtr( idvec[i] );
            if ( mesh )
            {
                mesh->WriteNASTRANElements( dat_fp, bdf_fp, nkey_fp, set_cnt );
            }
        }

        WriteConnectionPlanNASTRAN( bdf_fp );

        WriteNASTRANProperties( bdf_header_fp );

        WriteNASTRANMaterials( bdf_header_fp );

        fprintf( bdf_fp, "\nENDDATA\n" );
    }
}

namespace
{
    // A connection end: a fixed point copy and its gridpoint.
    struct ConnEnd
    {
        bool m_Valid = false;
        bool m_OnBody = false;
        FeaMesh* m_Mesh = nullptr;
        long long int m_Local = -1;   // Node index within the mesh, without its offset.
        long long int m_ID = -1;      // Gridpoint ID.
        vec3d m_Pnt;
        string m_Name;
    };

    // Which exported elements use each node of one mesh.
    struct MeshAdjacency
    {
        std::unordered_map < long long int, vector < int > > m_NodeElems;
        vector < vector < long long int > > m_ElemNodes;
        std::unordered_map < long long int, vec3d > m_Pnt;
        std::set < long long int > m_FixPtNodes;
    };

    void BuildAdjacency( FeaMesh* mesh, MeshAdjacency &adj )
    {
        for ( size_t i = 0; i < mesh->m_FeaElementVec.size(); i++ )
        {
            FeaElement* elem = mesh->m_FeaElementVec[i];
            if ( !elem || elem->GetElementType() == FeaElement::FEA_POINT_MASS )
            {
                continue;
            }

            // A beam's mid node is not written to NASTRAN, so it can't join a spider.
            vector < FeaNode* > nodes = elem->m_Corners;
            if ( elem->GetElementType() != FeaElement::FEA_BEAM )
            {
                nodes.insert( nodes.end(), elem->m_Mids.begin(), elem->m_Mids.end() );
            }

            int ie = (int)adj.m_ElemNodes.size();
            adj.m_ElemNodes.emplace_back();
            for ( size_t j = 0; j < nodes.size(); j++ )
            {
                if ( !nodes[j] )
                {
                    continue;
                }
                long long int id = nodes[j]->m_Index;
                adj.m_ElemNodes[ ie ].push_back( id );
                adj.m_NodeElems[ id ].push_back( ie );
                adj.m_Pnt[ id ] = nodes[j]->m_Pnt;
            }
        }

        for ( size_t i = 0; i < mesh->m_FixPntVec.size(); i++ )
        {
            for ( size_t k = 0; k < mesh->m_FixPntVec[i].m_NodeIndex.size(); k++ )
            {
                adj.m_FixPtNodes.insert( mesh->m_FixPntVec[i].m_NodeIndex[k] );
            }
        }
    }

    // The spider of a fixed point node: the nodes around it, in ID order.  It leaves out every fixed point node,
    // its own included, so a spider never ties two joints together.
    void FindSpider( FeaConnection* conn, const ConnEnd &end, MeshAdjacency &adj, vector < long long int > &ids, vector < vec3d > &pnts )
    {
        ids.clear();
        pnts.clear();

        if ( !end.m_OnBody || conn->m_SpiderMode() == vsp::FEA_SPIDER_NONE )
        {
            return;
        }

        std::set < long long int > found;
        found.insert( end.m_Local );

        if ( conn->m_SpiderMode() == vsp::FEA_SPIDER_RINGS )
        {
            vector < long long int > frontier( 1, end.m_Local );
            std::set < int > used_elems;
            for ( int r = 0; r < conn->m_SpiderRings() && !frontier.empty(); r++ )
            {
                vector < long long int > next;
                for ( size_t i = 0; i < frontier.size(); i++ )
                {
                    auto it = adj.m_NodeElems.find( frontier[i] );
                    if ( it == adj.m_NodeElems.end() )
                    {
                        continue;
                    }
                    for ( int ie : it->second )
                    {
                        if ( !used_elems.insert( ie ).second )
                        {
                            continue;
                        }
                        for ( long long int n : adj.m_ElemNodes[ ie ] )
                        {
                            if ( found.insert( n ).second )
                            {
                                next.push_back( n );
                            }
                        }
                    }
                }
                frontier = next;
            }
        }
        else // Radius
        {
            double r = conn->m_SpiderRadius() * end.m_Mesh->m_LenScale;
            vector < long long int > frontier( 1, end.m_Local );
            while ( !frontier.empty() )
            {
                vector < long long int > next;
                for ( size_t i = 0; i < frontier.size(); i++ )
                {
                    auto it = adj.m_NodeElems.find( frontier[i] );
                    if ( it == adj.m_NodeElems.end() )
                    {
                        continue;
                    }
                    for ( int ie : it->second )
                    {
                        for ( long long int n : adj.m_ElemNodes[ ie ] )
                        {
                            if ( found.count( n ) )
                            {
                                continue;
                            }
                            if ( dist( adj.m_Pnt[ n ], end.m_Pnt ) <= r )
                            {
                                found.insert( n );
                                next.push_back( n );
                            }
                        }
                    }
                }
                frontier = next;
            }
        }

        unsigned long long int noffset = end.m_Mesh->m_StructSettings.m_NodeOffset;
        for ( long long int n : found )
        {
            if ( adj.m_FixPtNodes.count( n ) )
            {
                continue;
            }
            ids.push_back( n + noffset );
            pnts.push_back( adj.m_Pnt[ n ] );
        }
    }

    // True when the points can't carry a moment through translations alone: fewer than three, or all in a line.
    bool Collinear( const vector < vec3d > &pnts )
    {
        if ( pnts.size() < 3 )
        {
            return true;
        }

        size_t ifar = 0;
        double dfar = 0;
        for ( size_t i = 1; i < pnts.size(); i++ )
        {
            double d = dist( pnts[i], pnts[0] );
            if ( d > dfar )
            {
                dfar = d;
                ifar = i;
            }
        }
        if ( dfar <= 0 )
        {
            return true;
        }

        vec3d axis = pnts[ ifar ] - pnts[0];
        for ( size_t i = 1; i < pnts.size(); i++ )
        {
            vec3d v = pnts[i] - pnts[0];
            if ( cross( axis, v ).mag() > 1.0e-6 * dfar * dfar )
            {
                return false;
            }
        }
        return true;
    }

    // The direction of the line the points lie closest to: from the first to the farthest from it.
    vec3d LineDirection( const vector < vec3d > &pnts )
    {
        vec3d axis;
        double dfar = 0;
        for ( size_t i = 1; i < pnts.size(); i++ )
        {
            double d = dist( pnts[i], pnts[0] );
            if ( d > dfar )
            {
                dfar = d;
                axis = pnts[i] - pnts[0];
            }
        }
        if ( dfar > 0 )
        {
            axis.normalize();
        }
        return axis;
    }

    // True when every point is on the same side of a plane through p, facing their centroid.
    bool OneSided( const vector < vec3d > &pnts, const vec3d &p )
    {
        if ( pnts.empty() )
        {
            return false;
        }
        vec3d c;
        double rmax = 0;
        for ( const vec3d &q : pnts )
        {
            c = c + q;
            rmax = std::max( rmax, dist( q, p ) );
        }
        c = c / (double)pnts.size();
        vec3d v = c - p;
        if ( v.mag() <= 1.0e-6 * rmax )
        {
            return false;
        }
        for ( const vec3d &q : pnts )
        {
            if ( dot( q - p, v ) <= 0 )
            {
                return false;
            }
        }
        return true;
    }

    // A fixed point's parent surface U or W direction at the point, or a zero vector.  For a point not on its
    // parent surface, the direction at the surface point nearest it.  pnt is in model units.
    vec3d ParentSurfDir( FeaFixPoint* fxpt, int isurf, const vec3d &pnt, bool udir )
    {
        if ( !fxpt )
        {
            return vec3d();
        }
        vec3d uvec, wvec, nvec;
        if ( fxpt->GetParentSurfFrame( isurf, uvec, wvec, nvec ) )
        {
            return udir ? uvec : wvec;
        }

        FeaPart* parent = StructureMgr.GetFeaPart( fxpt->m_ParentFeaPartID );
        if ( !parent )
        {
            return vec3d();
        }
        vector < VspSurf > surfs = parent->GetFeaPartSurfVec();
        if ( isurf < 0 || isurf >= (int)surfs.size() )
        {
            isurf = 0;
        }
        if ( surfs.empty() )
        {
            return vec3d();
        }
        double u, w;
        surfs[ isurf ].FindNearest01( u, w, pnt );
        vec3d d = udir ? surfs[ isurf ].CompTanU01( u, w ) : surfs[ isurf ].CompTanW01( u, w );
        return d;
    }

    // One generated load point: mid strip, a chord fraction behind the leading edge.  Model units.
    struct GenStrip
    {
        vec3d m_Pnt;
        string m_Name;
        vec3d m_UDir;
        vec3d m_WDir;
        vec3d m_Span;     // Inboard leading edge to outboard leading edge.
    };

    // The strips VSP2AVL makes of a Geom: its U tessellation within the sections (end caps left out), and
    // optionally its control surface edges too.  Each point sits as 1_Tools Script 1 puts it: the strip's
    // mean leading edge, plus the chord fraction times its mean chord along X.  Returns a problem, or "".
    string MakeGenStrips( FeaLoadAttach* la, vector < GenStrip > &strips )
    {
        strips.clear();
        Vehicle* veh = VehicleMgr.GetVehicle();
        Geom* geom = veh ? veh->FindGeom( la->m_GenGeomID ) : nullptr;
        if ( !geom )
        {
            return "has no Geom to generate load points on.";
        }

        string prefix = la->m_GenPrefix.empty() ? geom->GetName() + "_0" : la->m_GenPrefix;

        vector < SubSurface* > ssvec = geom->GetSubSurfVec();
        for ( int isurf = 0; isurf < geom->GetNumTotalSurfs(); isurf++ )
        {
            const VspSurf* surf = geom->GetSurfPtr( isurf );
            if ( !surf )
            {
                continue;
            }
            double umax = surf->GetUMax();
            if ( umax <= 0 )
            {
                continue;
            }

            int imain = geom->GetMainSurfID( isurf );
            double ulo = 0, uhi = umax;
            if ( geom->m_CapUMinOption() != vsp::NO_END_CAP && geom->GetCapUMinSuccess( imain ) )
            {
                ulo = geom->m_CapUMinOption() <= vsp::POINT_END_CAP ? 1.0 : 2.0;
            }
            if ( geom->m_CapUMaxOption() != vsp::NO_END_CAP && geom->GetCapUMaxSuccess( imain ) )
            {
                uhi = umax - ( geom->m_CapUMaxOption() <= vsp::POINT_END_CAP ? 1.0 : 2.0 );
            }

            vector < double > utess, wtess;
            geom->GetUWTessSurf( isurf, utess, wtess );
            vector < double > ub;
            for ( double u : utess )
            {
                if ( u >= ulo - 1.0e-9 && u <= uhi + 1.0e-9 )
                {
                    ub.push_back( u );
                }
            }
            if ( la->m_GenSplitControl() )
            {
                for ( SubSurface* ss : ssvec )
                {
                    SSControlSurf* cs = dynamic_cast < SSControlSurf* > ( ss );
                    if ( cs && cs->m_MainSurfIndx() == imain )
                    {
                        for ( double uc : { cs->m_UStart() * umax, cs->m_UEnd() * umax } )
                        {
                            if ( uc > ulo && uc < uhi )
                            {
                                ub.push_back( uc );
                            }
                        }
                    }
                }
            }
            std::sort( ub.begin(), ub.end() );
            vector < double > uniq;
            for ( double u : ub )
            {
                if ( uniq.empty() || u - uniq.back() > 1.0e-6 )
                {
                    uniq.push_back( u );
                }
            }

            string suffix = isurf == 0 ? "" : ( isurf == 1 ? "_YDUP" : "_C" + std::to_string( isurf ) );
            for ( size_t i = 0; i + 1 < uniq.size(); i++ )
            {
                double u0 = uniq[i] / umax, u1 = uniq[i + 1] / umax;
                vec3d le0 = surf->CompPnt01( u0, 0.5 ), le1 = surf->CompPnt01( u1, 0.5 );
                double c0 = dist( surf->CompPnt01( u0, 0.0 ), le0 );
                double c1 = dist( surf->CompPnt01( u1, 0.0 ), le1 );

                GenStrip st;
                st.m_Pnt = 0.5 * ( le0 + le1 ) + vec3d( la->m_GenChordFrac() * 0.5 * ( c0 + c1 ), 0, 0 );
                st.m_Span = le1 - le0;
                double um = 0.5 * ( u0 + u1 );
                st.m_UDir = surf->CompTanU01( um, 0.5 );
                st.m_WDir = surf->CompTanW01( um, 0.5 );
                char num[16];
                snprintf( num, sizeof( num ), "_S%04d", (int)i + 1 );
                st.m_Name = prefix + num + suffix;
                strips.push_back( st );
            }
        }

        if ( strips.empty() )
        {
            return "finds no strips on Geom " + geom->GetName() + ".";
        }
        return "";
    }

    bool HasRotation( const string &dof )
    {
        return dof.find_first_of( "456" ) != string::npos;
    }

    // The script's rule: a unit vector perpendicular to the bush, off global Z unless the bush is near vertical.
    vec3d PerpendicularOrient( const vec3d &a, const vec3d &b )
    {
        vec3d axis = b - a;
        axis.normalize();
        vec3d ref = std::abs( axis.z() ) < 0.9 ? vec3d( 0, 0, 1 ) : vec3d( 1, 0, 0 );
        vec3d v = cross( axis, ref );
        if ( v.mag() < 1.0e-12 )
        {
            v = cross( axis, vec3d( 0, 1, 0 ) );
        }
        v.normalize();
        return v;
    }

    string Pad8( long long int i )
    {
        char str[32];
        snprintf( str, sizeof( str ), "%8lld", i );
        return string( str );
    }

    string Pad8( const string &s )
    {
        char str[64];
        snprintf( str, sizeof( str ), "%8s", s.c_str() );
        return string( str );
    }

    // A free-field card, eight fields to a line after the name.
    void AppendNasCard( string &out, const string &name, const vector < string > &fields )
    {
        char str[16];
        snprintf( str, sizeof( str ), "%-8s", name.c_str() );
        out += str;
        for ( size_t i = 0; i < fields.size(); i++ )
        {
            if ( i > 0 && i % 8 == 0 )
            {
                out += "\n        ";
            }
            out += ",";
            out += fields[i];
        }
        out += "\n";
    }
}

void FeaMeshMgrSingleton::BuildConnectionPlan( FeaAssembly* fea_assembly, long long int connoffset, bool quiet )
{
    m_ConnPlan.clear();

    if ( !fea_assembly )
    {
        return;
    }

    long long int eid = connoffset + 1;
    long long int gid = connoffset + 1;

    // Messages go to the mesh log, and into the deck next to the connection they are about, so a scripted
    // export shows them too.
    auto warn = [&]( int iblock, const string &msg )
    {
        if ( !quiet )
        {
            addOutputText( msg + "\n" );
        }
        if ( iblock >= 0 && iblock < (int)m_ConnPlan.size() && !m_ConnPlan[ iblock ].m_Legacy )
        {
            m_ConnPlan[ iblock ].m_Notes.push_back( msg );
        }
    };

    std::map < FeaMesh*, MeshAdjacency > adjacency;
    auto adj_of = [&]( FeaMesh* mesh ) -> MeshAdjacency&
    {
        auto it = adjacency.find( mesh );
        if ( it == adjacency.end() )
        {
            it = adjacency.emplace( mesh, MeshAdjacency() ).first;
            BuildAdjacency( mesh, it->second );
        }
        return it->second;
    };

    auto resolve = [&]( const string &structid, const string &fixptid, int surfindex ) -> ConnEnd
    {
        ConnEnd end;
        FeaMesh* mesh = GetMeshPtr( structid );
        if ( !mesh )
        {
            return end;
        }
        FixPoint* fxpt = mesh->GetFixPointByID( fixptid );
        if ( !fxpt || surfindex < 0 || surfindex >= (int)fxpt->m_NodeIndex.size() || fxpt->m_NodeIndex[ surfindex ] < 0 )
        {
            return end;
        }
        end.m_Valid = true;
        end.m_OnBody = fxpt->m_OnBody;
        end.m_Mesh = mesh;
        end.m_Local = fxpt->m_NodeIndex[ surfindex ];
        end.m_ID = end.m_Local + mesh->m_StructSettings.m_NodeOffset;
        end.m_Pnt = fxpt->m_Pnt[ surfindex ];
        if ( fxpt->m_FeaPartIndex >= 0 && fxpt->m_FeaPartIndex < (int)mesh->m_FeaPartNameVec.size() )
        {
            end.m_Name = mesh->m_FeaPartNameVec[ fxpt->m_FeaPartIndex ];
        }
        return end;
    };

    auto bush_prop = [&]( FeaConnection* conn ) -> int
    {
        for ( size_t i = 0; i < m_SimplePropertyVec.size(); i++ )
        {
            if ( m_SimplePropertyVec[i].m_ID == conn->m_BushPropertyID && m_SimplePropertyVec[i].m_FeaPropertyType == vsp::FEA_BUSH )
            {
                return (int)i;
            }
        }
        return -1;
    };

    // RBE3s that share a reference node are merged, as one node can be the dependent of only one element.
    // Where each reference's RBE3 is: block, element.
    std::map < long long int, std::pair < int, int > > rbe3_of_ref;

    auto add_rbe3 = [&]( int iblock, long long int ref, const vec3d &refpnt, const string &dof, const vector < long long int > &ids, const vector < vec3d > &pnts )
    {
        auto it = rbe3_of_ref.find( ref );
        if ( it != rbe3_of_ref.end() )
        {
            ConnElem &e = m_ConnPlan[ it->second.first ].m_Elems[ it->second.second ];
            for ( size_t i = 0; i < ids.size(); i++ )
            {
                if ( !vector_contains_val( e.m_Nodes, ids[i] ) )
                {
                    e.m_Nodes.push_back( ids[i] );
                    e.m_Pnts.push_back( pnts[i] );
                }
            }
            if ( e.m_DOF != dof )
            {
                warn( iblock, "Warning: connection " + m_ConnPlan[ iblock ].m_Name + " shares its RBE3 reference node with connection " +
                              m_ConnPlan[ it->second.first ].m_Name + " but not its connected DOF.  Merged with DOF " + e.m_DOF + "." );
            }
            m_ConnPlan[ iblock ].m_Notes.push_back( "merged into RBE3 " + std::to_string( e.m_EID ) + " (connection " + m_ConnPlan[ it->second.first ].m_Name + ")" );
            return;
        }

        ConnElem e;
        e.m_Type = ConnElem::RBE3;
        e.m_EID = eid++;
        e.m_Ref = ref;
        e.m_RefPnt = refpnt;
        e.m_Nodes = ids;
        e.m_Pnts = pnts;
        e.m_DOF = dof;
        rbe3_of_ref[ ref ] = std::make_pair( iblock, (int)m_ConnPlan[ iblock ].m_Elems.size() );
        m_ConnPlan[ iblock ].m_Elems.push_back( e );
    };

    auto add_cbush = [&]( int iblock, FeaConnection* conn, int iprop, const long long int a, const vec3d &pa, const long long int b, const vec3d &pb )
    {
        ConnElem e;
        e.m_Type = ConnElem::CBUSH;
        e.m_EID = eid++;
        e.m_Ref = a;
        e.m_RefPnt = pa;
        e.m_Nodes.push_back( b );
        e.m_Pnts.push_back( pb );
        e.m_PropIndex = iprop;

        bool coincident = dist( pa, pb ) <= 1.0e-6;
        e.m_CID0 = coincident || conn->m_BushOrientMode() == vsp::FEA_BUSH_ORIENT_GLOBAL;
        if ( !e.m_CID0 )
        {
            e.m_Orient = PerpendicularOrient( pa, pb );
            if ( conn->m_BushOrientMode() == vsp::FEA_BUSH_ORIENT_VECTOR )
            {
                vec3d v( conn->m_BushOrientX(), conn->m_BushOrientY(), conn->m_BushOrientZ() );
                vec3d axis = pb - pa;
                if ( v.mag() > 0 && cross( v, axis ).mag() > 1.0e-6 * v.mag() * axis.mag() )
                {
                    e.m_Orient = v;
                }
                else
                {
                    warn( iblock, "Warning: connection " + conn->MakeName() + " has a CBUSH orientation vector along the bush.  Used a perpendicular one." );
                }
            }
        }
        m_ConnPlan[ iblock ].m_Elems.push_back( e );
    };

    // Manual RBE2s wait until every other element's dependents are known, to check them against.
    vector < std::pair < int, ConnElem > > pending_rbe2;

    for ( size_t ic = 0; ic < fea_assembly->m_ConnectionVec.size(); ic++ )
    {
        FeaConnection* conn = fea_assembly->m_ConnectionVec[ ic ];
        if ( !conn )
        {
            continue;
        }

        ConnEnd ref = resolve( conn->m_StartStructID, conn->m_StartFixPtID, conn->m_StartFixPtSurfIndex() );

        vector < ConnEnd > ends;
        vector < string > skipped;
        vector < FeaConnPoint > conn_pts = conn->GetConnectedPts();
        for ( size_t i = 0; i < conn_pts.size(); i++ )
        {
            ConnEnd end = resolve( conn_pts[i].m_StructID, conn_pts[i].m_FixPtID, conn_pts[i].m_SurfIndex );
            if ( end.m_Valid && ( !ref.m_Valid || end.m_ID != ref.m_ID ) )
            {
                ends.push_back( end );
            }
            else if ( conn->m_ConnType() == vsp::FEA_CONN_MANUAL && ref.m_Valid )
            {
                skipped.push_back( "Warning: connection " + conn->MakeName() + " skips Connected Point " + std::to_string( i + 1 ) + ", which has no gridpoint or is the Ref Point." );
            }
        }

        // As before, a connection without both its gridpoints writes nothing.
        if ( !ref.m_Valid || ends.empty() )
        {
            continue;
        }

        int iblock = (int)m_ConnPlan.size();
        m_ConnPlan.emplace_back();
        m_ConnPlan[ iblock ].m_Name = conn->MakeName();
        m_ConnPlan[ iblock ].m_Legacy = conn->m_ConnType() == vsp::FEA_CONN_RBE2;
        for ( const string &msg : skipped )
        {
            warn( iblock, msg );
        }

        BitMask dof_mask = conn->GetAsBitMask();
        string dof = dof_mask.AsNASTRAN();

        const ConnEnd &end = ends[0];
        int type = conn->m_ConnType();

        int iprop = -1;
        if ( conn->UsesBush() )
        {
            iprop = bush_prop( conn );
            if ( iprop < 0 )
            {
                warn( iblock, "Error: connection " + conn->MakeName() + " has no bush property.  Not written." );
                continue;
            }
        }

        if ( ( type == vsp::FEA_CONN_RBE3 || type == vsp::FEA_CONN_RBE3_CBUSH_RBE3 ||
               ( type == vsp::FEA_CONN_MANUAL && conn->m_ManualElem() == vsp::FEA_MANUAL_RBE3 ) ) && dof.empty() )
        {
            warn( iblock, "Warning: connection " + conn->MakeName() + " has no connected DOF.  Its RBE3 uses 123." );
            dof = "123";
        }

        if ( type == vsp::FEA_CONN_RBE2 )
        {
            // The original connection, written as it always was.
            ConnElem e;
            e.m_Type = ConnElem::RBE2;
            e.m_EID = eid++;
            e.m_Ref = ref.m_ID;
            e.m_RefPnt = ref.m_Pnt;
            e.m_Nodes.push_back( end.m_ID );
            e.m_Pnts.push_back( end.m_Pnt );
            e.m_DOF = dof;
            m_ConnPlan[ iblock ].m_Elems.push_back( e );
        }
        else if ( type == vsp::FEA_CONN_CBUSH )
        {
            add_cbush( iblock, conn, iprop, ref.m_ID, ref.m_Pnt, end.m_ID, end.m_Pnt );
        }
        else if ( type == vsp::FEA_CONN_RBE3 )
        {
            vector < long long int > ids( 1, end.m_ID );
            vector < vec3d > pnts( 1, end.m_Pnt );
            vector < long long int > sids;
            vector < vec3d > spnts;
            FindSpider( conn, end, adj_of( end.m_Mesh ), sids, spnts );
            ids.insert( ids.end(), sids.begin(), sids.end() );
            pnts.insert( pnts.end(), spnts.begin(), spnts.end() );

            add_rbe3( iblock, ref.m_ID, ref.m_Pnt, dof, ids, pnts );
        }
        else if ( type == vsp::FEA_CONN_RBE3_CBUSH_RBE3 )
        {
            if ( ref.m_OnBody && end.m_OnBody )
            {
                // Both bush nodes midway, so each RBE3 spans half the gap and the CBUSH has no length.
                vec3d mid = 0.5 * ( ref.m_Pnt + end.m_Pnt );
                ConnGrid ga, gb;
                ga.m_ID = gid++;
                ga.m_Pnt = mid;
                gb.m_ID = gid++;
                gb.m_Pnt = mid;
                m_ConnPlan[ iblock ].m_Grids.push_back( ga );
                m_ConnPlan[ iblock ].m_Grids.push_back( gb );

                const ConnEnd* sides[2] = { &ref, &end };
                long long int refs[2] = { ga.m_ID, gb.m_ID };
                for ( int k = 0; k < 2; k++ )
                {
                    vector < long long int > ids( 1, sides[k]->m_ID );
                    vector < vec3d > pnts( 1, sides[k]->m_Pnt );
                    vector < long long int > sids;
                    vector < vec3d > spnts;
                    FindSpider( conn, *sides[k], adj_of( sides[k]->m_Mesh ), sids, spnts );
                    ids.insert( ids.end(), sids.begin(), sids.end() );
                    pnts.insert( pnts.end(), spnts.begin(), spnts.end() );
                    add_rbe3( iblock, refs[k], mid, dof, ids, pnts );
                }

                add_cbush( iblock, conn, iprop, ga.m_ID, mid, gb.m_ID, mid );
            }
            else if ( ref.m_OnBody || end.m_OnBody )
            {
                // One end off the body: as make_connections does, that free node is the reference of one RBE3
                // on the other end and its spider, shared with every other connection to it.  No CBUSH.
                const ConnEnd &free_end = ref.m_OnBody ? end : ref;
                const ConnEnd &body_end = ref.m_OnBody ? ref : end;

                vector < long long int > ids( 1, body_end.m_ID );
                vector < vec3d > pnts( 1, body_end.m_Pnt );
                vector < long long int > sids;
                vector < vec3d > spnts;
                FindSpider( conn, body_end, adj_of( body_end.m_Mesh ), sids, spnts );
                ids.insert( ids.end(), sids.begin(), sids.end() );
                pnts.insert( pnts.end(), spnts.begin(), spnts.end() );

                m_ConnPlan[ iblock ].m_Notes.push_back( "off-body end " + std::to_string( free_end.m_ID ) + ": one RBE3, no CBUSH" );
                add_rbe3( iblock, free_end.m_ID, free_end.m_Pnt, dof, ids, pnts );
            }
            else
            {
                warn( iblock, "Warning: connection " + conn->MakeName() + " joins two off-body points, which have no spiders.  Written as a CBUSH between them." );
                add_cbush( iblock, conn, iprop, ref.m_ID, ref.m_Pnt, end.m_ID, end.m_Pnt );
            }
        }
        else if ( type == vsp::FEA_CONN_MANUAL )
        {
            vector < long long int > ids;
            vector < vec3d > pnts;
            for ( size_t i = 0; i < ends.size(); i++ )
            {
                if ( !vector_contains_val( ids, ends[i].m_ID ) )
                {
                    ids.push_back( ends[i].m_ID );
                    pnts.push_back( ends[i].m_Pnt );
                }
            }

            if ( conn->m_ManualElem() == vsp::FEA_MANUAL_RBE3 )
            {
                add_rbe3( iblock, ref.m_ID, ref.m_Pnt, dof, ids, pnts );
            }
            else
            {
                ConnElem e;
                e.m_Type = ConnElem::RBE2;
                e.m_Ref = ref.m_ID;
                e.m_RefPnt = ref.m_Pnt;
                e.m_Nodes = ids;
                e.m_Pnts = pnts;
                e.m_DOF = dof;
                pending_rbe2.emplace_back( iblock, e );
            }
        }
    }

    // Load attachments: one RBE3 from each load point to the nodes of its rule's properties around it.
    if ( !fea_assembly->m_LoadAttachVec.empty() )
    {
        // Nodes a connection already makes dependent.
        std::set < long long int > conn_deps;
        for ( const ConnBlock &block : m_ConnPlan )
        {
            for ( const ConnElem &e : block.m_Elems )
            {
                if ( e.m_Type == ConnElem::RBE2 )
                {
                    conn_deps.insert( e.m_Nodes.begin(), e.m_Nodes.end() );
                }
                else if ( e.m_Type == ConnElem::RBE3 )
                {
                    conn_deps.insert( e.m_Ref );
                }
            }
        }
        for ( const auto &p : pending_rbe2 )
        {
            conn_deps.insert( p.second.m_Nodes.begin(), p.second.m_Nodes.end() );
        }

        std::set < long long int > attached;           // Load point gridpoints already given an RBE3.
        std::map < long long int, int > node_use;       // How many load points take each node.
        vector < std::pair < int, int > > made;         // Block and element of each load RBE3, for the shared node check.

        for ( FeaLoadAttach* la : fea_assembly->m_LoadAttachVec )
        {
            if ( !la )
            {
                continue;
            }

            int iblock = (int)m_ConnPlan.size();
            m_ConnPlan.emplace_back();
            m_ConnPlan[ iblock ].m_Name = la->GetName();
            m_ConnPlan[ iblock ].m_Label = "Load attachment";
            m_ConnPlan[ iblock ].m_SourceID = la->GetID();

            // The node pool: every exported node of an element with one of the rule's properties.
            vector < int > props;
            for ( const string &pid : la->m_PropertyIDVec )
            {
                for ( size_t i = 0; i < m_SimplePropertyVec.size(); i++ )
                {
                    if ( m_SimplePropertyVec[i].m_ID == pid )
                    {
                        props.push_back( (int)i );
                    }
                }
            }
            if ( props.empty() )
            {
                warn( iblock, "Warning: load attachment " + la->GetName() + " has no properties to attach to.  Not written." );
                continue;
            }

            vector < long long int > pool_ids;
            vector < vec3d > pool_pnts;
            std::set < long long int > in_pool;
            for ( const string &sid : fea_assembly->m_StructIDVec )
            {
                FeaMesh* mesh = GetMeshPtr( sid );
                if ( !mesh )
                {
                    continue;
                }
                const MeshAdjacency &adj = adj_of( mesh );
                unsigned long long int noffset = mesh->m_StructSettings.m_NodeOffset;
                for ( size_t j = 0; j < mesh->m_FeaElementVec.size(); j++ )
                {
                    FeaElement* elem = mesh->m_FeaElementVec[j];
                    if ( !elem || elem->GetElementType() == FeaElement::FEA_POINT_MASS ||
                         !vector_contains_val( props, mesh->ElementPropertyIndex( (int)j ) ) )
                    {
                        continue;
                    }
                    vector < FeaNode* > nodes = elem->m_Corners;
                    if ( elem->GetElementType() != FeaElement::FEA_BEAM )
                    {
                        nodes.insert( nodes.end(), elem->m_Mids.begin(), elem->m_Mids.end() );
                    }
                    for ( FeaNode* n : nodes )
                    {
                        if ( !n || ( la->m_SkipFixPtNodes() && adj.m_FixPtNodes.count( n->m_Index ) ) )
                        {
                            continue;
                        }
                        long long int id = n->m_Index + noffset;
                        if ( in_pool.insert( id ).second )
                        {
                            pool_ids.push_back( id );
                            pool_pnts.push_back( n->m_Pnt );
                        }
                    }
                }
            }

            // The load points: fixed points, then the generated ones.
            struct LoadPt
            {
                bool m_Valid = false;
                long long int m_ID = -1;
                vec3d m_Pnt;              // Mesh units.
                string m_Name;
                FeaFixPoint* m_FixPt = nullptr;
                int m_SurfIndex = 0;
                bool m_Gen = false;
                vec3d m_UDir, m_WDir;     // Generated: the Geom's U and W directions at the point.
                double m_StripWidth = 0;  // Generated: across the strip, along the slab direction, set below.
                vec3d m_StripSpan;        // Generated: from the strip's inboard edge to its outboard one, at the LE.
            };
            vector < LoadPt > lpts;

            double gscale = 1.0;
            for ( const string &sid : fea_assembly->m_StructIDVec )
            {
                FeaMesh* mesh = GetMeshPtr( sid );
                if ( mesh && mesh->m_LenScale > 0 )
                {
                    gscale = mesh->m_LenScale;
                    break;
                }
            }

            for ( const FeaConnPoint &pt : la->GetLoadPts( fea_assembly ) )
            {
                ConnEnd ref = resolve( pt.m_StructID, pt.m_FixPtID, pt.m_SurfIndex );
                FeaPart* part = StructureMgr.GetFeaPart( pt.m_FixPtID );
                LoadPt lp;
                lp.m_Valid = ref.m_Valid;
                lp.m_ID = ref.m_ID;
                lp.m_Pnt = ref.m_Pnt;
                lp.m_Name = ( part ? part->GetName() : pt.m_FixPtID ) + ( pt.m_SurfIndex > 0 ? "_" + std::to_string( pt.m_SurfIndex ) : "" );
                lp.m_FixPt = dynamic_cast < FeaFixPoint* > ( part );
                lp.m_SurfIndex = pt.m_SurfIndex;
                lpts.push_back( lp );
            }

            if ( la->m_GenFlag() )
            {
                vector < GenStrip > strips;
                string err = MakeGenStrips( la, strips );
                if ( !err.empty() )
                {
                    warn( iblock, "Warning: load attachment " + la->GetName() + " " + err );
                }
                for ( const GenStrip &st : strips )
                {
                    ConnGrid g;
                    g.m_ID = gid++;
                    g.m_Pnt = st.m_Pnt * gscale;
                    m_ConnPlan[ iblock ].m_Grids.push_back( g );
                    m_ConnPlan[ iblock ].m_Notes.push_back( st.m_Name + " = GRID " + std::to_string( g.m_ID ) );

                    LoadPt lp;
                    lp.m_Valid = true;
                    lp.m_ID = g.m_ID;
                    lp.m_Pnt = g.m_Pnt;
                    lp.m_Name = st.m_Name;
                    lp.m_Gen = true;
                    lp.m_UDir = st.m_UDir;
                    lp.m_WDir = st.m_WDir;
                    lp.m_StripSpan = st.m_Span * gscale;
                    lpts.push_back( lp );
                }
            }

            if ( lpts.empty() )
            {
                warn( iblock, "Warning: load attachment " + la->GetName() + " has no load points." );
            }

            for ( const LoadPt &lp : lpts )
            {
                const string &ptname = lp.m_Name;

                if ( !lp.m_Valid )
                {
                    warn( iblock, "Warning: load attachment " + la->GetName() + " load point " + ptname + " has no gridpoint.  Skipped." );
                    continue;
                }
                if ( conn_deps.count( lp.m_ID ) )
                {
                    warn( iblock, "Error: load attachment " + la->GetName() + " load point " + ptname + " (gridpoint " + std::to_string( lp.m_ID ) +
                                  ") is already the dependent of a connection.  No RBE3 written for it." );
                    continue;
                }
                if ( !attached.insert( lp.m_ID ).second )
                {
                    warn( iblock, "Warning: load attachment " + la->GetName() + " load point " + ptname + " (gridpoint " + std::to_string( lp.m_ID ) +
                                  ") is already attached by an earlier rule, which wins." );
                    continue;
                }

                double scale = gscale;
                double tol = la->m_Tol() * scale;

                bool sphere = la->m_Region() == vsp::FEA_LOAD_SPHERE;
                vec3d dir;
                switch ( la->m_Region() )
                {
                case vsp::FEA_LOAD_SLAB_X:
                    dir = vec3d( 1, 0, 0 );
                    break;
                case vsp::FEA_LOAD_SLAB_Y:
                    dir = vec3d( 0, 1, 0 );
                    break;
                case vsp::FEA_LOAD_SLAB_Z:
                    dir = vec3d( 0, 0, 1 );
                    break;
                case vsp::FEA_LOAD_SLAB_VECTOR:
                    dir = vec3d( la->m_VecX(), la->m_VecY(), la->m_VecZ() );
                    break;
                case vsp::FEA_LOAD_SLAB_PARENT_U:
                case vsp::FEA_LOAD_SLAB_PARENT_W:
                    if ( lp.m_Gen )
                    {
                        dir = la->m_Region() == vsp::FEA_LOAD_SLAB_PARENT_U ? lp.m_UDir : lp.m_WDir;
                    }
                    else
                    {
                        dir = ParentSurfDir( lp.m_FixPt, lp.m_SurfIndex, lp.m_Pnt / scale, la->m_Region() == vsp::FEA_LOAD_SLAB_PARENT_U );
                    }
                    break;
                }
                if ( !sphere )
                {
                    if ( dir.mag() <= 0 )
                    {
                        warn( iblock, "Warning: load attachment " + la->GetName() + " load point " + ptname + " has no slab direction.  Skipped." );
                        continue;
                    }
                    dir.normalize();
                }

                // From the strip: half its width across the slab (or its span for a sphere), times the factor.
                if ( la->m_AutoTol() && lp.m_Gen )
                {
                    double width = sphere ? lp.m_StripSpan.mag() : std::abs( dot( lp.m_StripSpan, dir ) );
                    tol = std::max( 0.5 * width * la->m_AutoTolFactor(), la->m_MinTol() * scale );
                }

                vec3d refpnt = lp.m_Pnt;
                long long int refid = lp.m_ID;
                ConnEnd ref;
                ref.m_ID = refid;
                ref.m_Pnt = refpnt;

                vector < std::pair < double, int > > near;
                for ( size_t i = 0; i < pool_ids.size(); i++ )
                {
                    if ( pool_ids[i] == ref.m_ID )
                    {
                        continue;
                    }
                    vec3d d = pool_pnts[i] - ref.m_Pnt;
                    double off = sphere ? d.mag() : std::abs( dot( d, dir ) );
                    if ( off <= tol )
                    {
                        near.emplace_back( d.mag(), (int)i );
                    }
                }
                std::sort( near.begin(), near.end() );
                if ( la->m_MaxNodes() > 0 && (int)near.size() > la->m_MaxNodes() )
                {
                    near.resize( la->m_MaxNodes() );
                }

                if ( near.size() < 3 )
                {
                    warn( iblock, "Warning: load attachment " + la->GetName() + " load point " + ptname + " finds " + std::to_string( near.size() ) +
                                  " node(s), fewer than 3.  No RBE3 written for it.  Widen the region or check the properties." );
                    continue;
                }

                // In ID order, as the deck reads best.
                vector < int > pick;
                for ( const auto &n : near )
                {
                    pick.push_back( n.second );
                }
                std::sort( pick.begin(), pick.end(), [&]( int a, int b ) { return pool_ids[a] < pool_ids[b]; } );

                ConnElem e;
                e.m_Type = ConnElem::RBE3;
                e.m_EID = eid++;
                e.m_Ref = ref.m_ID;
                e.m_RefPnt = ref.m_Pnt;
                e.m_DOF = "123";
                for ( int i : pick )
                {
                    e.m_Nodes.push_back( pool_ids[i] );
                    e.m_Pnts.push_back( pool_pnts[i] );
                    node_use[ pool_ids[i] ]++;
                }

                bool line = Collinear( e.m_Pnts );
                if ( la->m_RefC() == vsp::FEA_LOAD_REFC_123 )
                {
                    e.m_RefC = "123";
                }
                else if ( la->m_RefC() == vsp::FEA_LOAD_REFC_123456 || !line )
                {
                    e.m_RefC = "123456";
                }
                else
                {
                    // Nodes in a line can't turn the point about that line, so leave out the axis closest to it.
                    vec3d l = LineDirection( e.m_Pnts );
                    int skip = 0;
                    for ( int k = 1; k < 3; k++ )
                    {
                        if ( std::abs( l[k] ) > std::abs( l[skip] ) )
                        {
                            skip = k;
                        }
                    }
                    e.m_RefC = "123";
                    for ( int k = 0; k < 3; k++ )
                    {
                        if ( k != skip )
                        {
                            e.m_RefC += (char)( '4' + k );
                        }
                    }
                }

                if ( line )
                {
                    warn( iblock, "Warning: load attachment " + la->GetName() + " load point " + ptname + " has its nodes in a line.  REFC " + e.m_RefC + "." );
                }
                else if ( OneSided( e.m_Pnts, ref.m_Pnt ) )
                {
                    warn( iblock, "Warning: load attachment " + la->GetName() + " load point " + ptname + " has all its nodes on one side of it." );
                }

                m_ConnPlan[ iblock ].m_Notes.push_back( ptname + ": " + std::to_string( e.m_Nodes.size() ) + " nodes" );
                made.emplace_back( iblock, (int)m_ConnPlan[ iblock ].m_Elems.size() );
                m_ConnPlan[ iblock ].m_Elems.push_back( e );
            }
        }

        // Nodes shared by neighbouring points are fine; by many, the region is likely too wide for the point spacing.
        for ( const auto &m : made )
        {
            const ConnElem &e = m_ConnPlan[ m.first ].m_Elems[ m.second ];
            int most = 0;
            for ( long long int n : e.m_Nodes )
            {
                most = std::max( most, node_use[ n ] );
            }
            if ( most > 2 )
            {
                warn( m.first, "Warning: load attachment RBE3 " + std::to_string( e.m_EID ) + " shares nodes with " + std::to_string( most - 1 ) +
                               " other load points.  Its region may be too wide for the point spacing." );
            }
        }
    }

    // A node can be the dependent of one rigid element only, and can't also be constrained.
    std::map < long long int, int > dependents;
    for ( size_t ib = 0; ib < m_ConnPlan.size(); ib++ )
    {
        for ( const ConnElem &e : m_ConnPlan[ ib ].m_Elems )
        {
            if ( e.m_Type == ConnElem::RBE2 )
            {
                for ( long long int n : e.m_Nodes )
                {
                    dependents[ n ]++;
                }
            }
            else if ( e.m_Type == ConnElem::RBE3 )
            {
                dependents[ e.m_Ref ]++;
            }
        }
    }
    std::set < long long int > constrained;
    for ( const string &id : fea_assembly->m_StructIDVec )
    {
        FeaMesh* mesh = GetMeshPtr( id );
        if ( !mesh )
        {
            continue;
        }
        unsigned long long int noffset = mesh->m_StructSettings.m_NodeOffset;
        for ( size_t j = 0; j < mesh->m_FeaNodeVec.size(); j++ )
        {
            if ( j < mesh->m_FeaNodeVecUsed.size() && mesh->m_FeaNodeVecUsed[j] && mesh->m_FeaNodeVec[j]->m_BCs.AsNum() != 0 )
            {
                constrained.insert( mesh->m_FeaNodeVec[j]->m_Index + noffset );
            }
        }
    }

    for ( auto &p : pending_rbe2 )
    {
        ConnBlock &block = m_ConnPlan[ p.first ];
        string bad;
        for ( long long int n : p.second.m_Nodes )
        {
            if ( dependents[ n ] > 0 || constrained.count( n ) || n == p.second.m_Ref )
            {
                bad += ( bad.empty() ? "" : ", " ) + std::to_string( n );
            }
        }

        if ( !bad.empty() )
        {
            warn( p.first, "Error: manual RBE2 connection " + block.m_Name + " not written.  Its Connected Point gridpoint(s) " + bad +
                           " are already the dependent of another rigid element or constrained.  Use the RBE3 switch instead." );
            continue;
        }

        p.second.m_EID = eid++;
        block.m_Elems.push_back( p.second );
        for ( long long int n : p.second.m_Nodes )
        {
            dependents[ n ]++;
        }
    }

    // Report each node once, next to the first connection that makes it a dependent.
    for ( size_t ib = 0; ib < m_ConnPlan.size(); ib++ )
    {
        for ( const ConnElem &e : m_ConnPlan[ ib ].m_Elems )
        {
            vector < long long int > deps;
            if ( e.m_Type == ConnElem::RBE2 )
            {
                deps = e.m_Nodes;
            }
            else if ( e.m_Type == ConnElem::RBE3 )
            {
                deps.push_back( e.m_Ref );
            }

            for ( long long int n : deps )
            {
                if ( dependents[ n ] > 1 )
                {
                    warn( (int)ib, "Warning: gridpoint " + std::to_string( n ) + " is the dependent of more than one connection's rigid element." );
                    dependents[ n ] = 1;
                }
                if ( constrained.count( n ) )
                {
                    warn( (int)ib, "Warning: gridpoint " + std::to_string( n ) + " is constrained and also a connection's dependent node." );
                    constrained.erase( n );
                }
            }
        }
    }

    // An RBE3 that carries only translations needs its independents out of line, or it can't carry moments.
    for ( size_t ib = 0; ib < m_ConnPlan.size(); ib++ )
    {
        for ( const ConnElem &e : m_ConnPlan[ ib ].m_Elems )
        {
            if ( e.m_Type == ConnElem::RBE3 && !HasRotation( e.m_DOF ) && Collinear( e.m_Pnts ) )
            {
                warn( (int)ib, "Warning: RBE3 " + std::to_string( e.m_EID ) + " has its independent nodes in a line"
                               " or fewer than three of them, so it can't carry a moment about that line.  Use RBE2 or CBUSH there." );
            }
        }
    }

    m_ConnNextNode = gid;
    m_ConnNextElem = eid;
}

void FeaMeshMgrSingleton::WriteConnectionPlanNASTRAN( FILE* bdf_fp )
{
    if ( !bdf_fp )
    {
        return;
    }

    for ( const ConnBlock &block : m_ConnPlan )
    {
        for ( const ConnElem &e : block.m_Elems )
        {
            if ( e.m_Type == ConnElem::CBUSH && e.m_PropIndex >= 0 )
            {
                MarkPropMatUsed( e.m_PropIndex );
            }
        }
    }

    for ( const ConnBlock &block : m_ConnPlan )
    {
        string out = "$ " + block.m_Label + " " + block.m_Name + "\n";
        for ( const string &note : block.m_Notes )
        {
            out += "$   " + note + "\n";
        }

        for ( const ConnGrid &g : block.m_Grids )
        {
            string fmt = "GRID    ,%8lld,        ," + StringUtil::NasFmt( g.m_Pnt[0] ) + "," + StringUtil::NasFmt( g.m_Pnt[1] ) + "," + StringUtil::NasFmt( g.m_Pnt[2] ) + "\n";
            char str[256];
            snprintf( str, sizeof( str ), fmt.c_str(), g.m_ID, g.m_Pnt[0], g.m_Pnt[1], g.m_Pnt[2] );
            out += str;
        }

        for ( const ConnElem &e : block.m_Elems )
        {
            if ( e.m_Type == ConnElem::RBE2 && e.m_Nodes.size() == 1 )
            {
                // Exactly as the original connection.
                char str[256];
                snprintf( str, sizeof( str ), "RBE2    ,%8d,%8d,%s,%8d\n", (int)e.m_EID, (int)e.m_Ref, e.m_DOF.c_str(), (int)e.m_Nodes[0] );
                out += str;
            }
            else if ( e.m_Type == ConnElem::RBE2 )
            {
                vector < string > f = { Pad8( e.m_EID ), Pad8( e.m_Ref ), Pad8( e.m_DOF ) };
                for ( long long int n : e.m_Nodes )
                {
                    f.push_back( Pad8( n ) );
                }
                AppendNasCard( out, "RBE2", f );
            }
            else if ( e.m_Type == ConnElem::RBE3 )
            {
                vector < string > f = { Pad8( e.m_EID ), "        ", Pad8( e.m_Ref ), Pad8( e.m_RefC ), StringUtil::NasReal( 1.0 ), Pad8( e.m_DOF ) };
                for ( long long int n : e.m_Nodes )
                {
                    f.push_back( Pad8( n ) );
                }
                AppendNasCard( out, "RBE3", f );
            }
            else if ( e.m_Type == ConnElem::CBUSH )
            {
                vector < string > f = { Pad8( e.m_EID ), Pad8( (long long int)( e.m_PropIndex + 1 ) ), Pad8( e.m_Ref ), Pad8( e.m_Nodes[0] ) };
                if ( e.m_CID0 )
                {
                    f.insert( f.end(), { "        ", "        ", "        ", Pad8( 0LL ) } );
                }
                else
                {
                    f.insert( f.end(), { StringUtil::NasReal( e.m_Orient.x() ), StringUtil::NasReal( e.m_Orient.y() ), StringUtil::NasReal( e.m_Orient.z() ) } );
                }
                AppendNasCard( out, "CBUSH", f );
            }
        }

        out += "\n";
        fputs( out.c_str(), bdf_fp );
    }
}

namespace
{
    // One term of a CalculiX *EQUATION.
    struct CcxTerm
    {
        long long int m_Node;
        int m_DOF;
        double m_Coef;
    };

    string CcxReal( double v )
    {
        // CalculiX misreads some short exponent forms, such as 1e-6, in *SPRING data.  Always write the long one.
        char str[64];
        snprintf( str, sizeof( str ), "%.9E", v );
        return string( str );
    }

    // An equation, four terms to a line.  The first term is the dependent one.
    void AppendCcxEquation( string &out, const vector < CcxTerm > &terms )
    {
        out += "*EQUATION\n" + std::to_string( terms.size() ) + "\n";
        for ( size_t i = 0; i < terms.size(); i++ )
        {
            out += std::to_string( terms[i].m_Node ) + "," + std::to_string( terms[i].m_DOF ) + "," + CcxReal( terms[i].m_Coef );
            out += ( i % 4 == 3 || i + 1 == terms.size() ) ? "\n" : ",";
        }
    }

    // How a point's translations follow a reference's motion ( ux, uy, uz, rx, ry, rz ): u = u_ref + rot x r.
    void RigidRow( int comp, const vec3d &r, double row[6] )
    {
        for ( int k = 0; k < 6; k++ )
        {
            row[k] = 0;
        }
        row[ comp ] = 1;
        if ( comp == 0 )
        {
            row[4] = r.z();
            row[5] = -r.y();
        }
        else if ( comp == 1 )
        {
            row[3] = -r.z();
            row[5] = r.x();
        }
        else
        {
            row[3] = r.y();
            row[4] = -r.x();
        }
    }

    // Invert a symmetric 6x6 matrix in place.  False when it is singular.
    bool Invert6( double a[6][6] )
    {
        double inv[6][6];
        double scale = 0;
        for ( int i = 0; i < 6; i++ )
        {
            for ( int j = 0; j < 6; j++ )
            {
                inv[i][j] = ( i == j ) ? 1.0 : 0.0;
            }
            scale = std::max( scale, std::abs( a[i][i] ) );
        }
        if ( scale <= 0 )
        {
            return false;
        }

        for ( int c = 0; c < 6; c++ )
        {
            int p = c;
            for ( int r = c + 1; r < 6; r++ )
            {
                if ( std::abs( a[r][c] ) > std::abs( a[p][c] ) )
                {
                    p = r;
                }
            }
            if ( std::abs( a[p][c] ) < 1.0e-10 * scale )
            {
                return false;
            }
            for ( int k = 0; k < 6; k++ )
            {
                std::swap( a[c][k], a[p][k] );
                std::swap( inv[c][k], inv[p][k] );
            }
            double d = a[c][c];
            for ( int k = 0; k < 6; k++ )
            {
                a[c][k] /= d;
                inv[c][k] /= d;
            }
            for ( int r = 0; r < 6; r++ )
            {
                if ( r != c && a[r][c] != 0 )
                {
                    double f = a[r][c];
                    for ( int k = 0; k < 6; k++ )
                    {
                        a[r][k] -= f * a[c][k];
                        inv[r][k] -= f * inv[c][k];
                    }
                }
            }
        }

        for ( int i = 0; i < 6; i++ )
        {
            for ( int j = 0; j < 6; j++ )
            {
                a[i][j] = inv[i][j];
            }
        }
        return true;
    }

    vector < int > DOFDigits( const string &dof, int lo, int hi )
    {
        vector < int > d;
        for ( char c : dof )
        {
            if ( c - '0' >= lo && c - '0' <= hi )
            {
                d.push_back( c - '0' );
            }
        }
        return d;
    }
}

// CalculiX has no RBE3 or CBUSH, and its equations can't reach a shell or beam node's rotations.  Each element is
// written as equations and springs on translations.  A node that belongs to no shell or beam element and needs
// rotations gets a rotation node: a node whose three displacements are its rotations about X, Y and Z.
void FeaMeshMgrSingleton::WriteConnectionPlanCalculix( FILE* fp, FeaAssembly* fea_assembly )
{
    if ( !fp || !fea_assembly )
    {
        return;
    }

    // Nodes that belong to a shell or beam, and the constraints on every node.
    std::set < long long int > part_nodes;
    std::map < long long int, BitMask > node_bcs;
    for ( const string &id : fea_assembly->m_StructIDVec )
    {
        FeaMesh* mesh = GetMeshPtr( id );
        if ( !mesh )
        {
            continue;
        }
        unsigned long long int noffset = mesh->m_StructSettings.m_NodeOffset;
        for ( FeaElement* elem : mesh->m_FeaElementVec )
        {
            if ( !elem || elem->GetElementType() == FeaElement::FEA_POINT_MASS )
            {
                continue;
            }
            for ( FeaNode* n : elem->m_Corners )
            {
                if ( n )
                {
                    part_nodes.insert( n->m_Index + noffset );
                }
            }
            for ( FeaNode* n : elem->m_Mids )
            {
                if ( n )
                {
                    part_nodes.insert( n->m_Index + noffset );
                }
            }
        }
        for ( size_t j = 0; j < mesh->m_FeaNodeVec.size(); j++ )
        {
            if ( j < mesh->m_FeaNodeVecUsed.size() && mesh->m_FeaNodeVecUsed[j] && mesh->m_FeaNodeVec[j]->m_BCs.AsNum() != 0 )
            {
                node_bcs[ mesh->m_FeaNodeVec[j]->m_Index + noffset ] = mesh->m_FeaNodeVec[j]->m_BCs;
            }
        }
    }

    long long int next_node = m_ConnNextNode;
    long long int next_elem = m_ConnNextElem;

    // Rotation nodes, made the first time a free node needs one.  Written with the block that makes them.
    std::map < long long int, long long int > rot_node;
    std::map < long long int, vec3d > rot_pnt;
    string new_nodes, new_bcs;
    auto rotation_of = [&]( long long int n, const vec3d &p ) -> long long int
    {
        if ( part_nodes.count( n ) )
        {
            return -1;
        }
        auto it = rot_node.find( n );
        if ( it != rot_node.end() )
        {
            return it->second;
        }
        long long int r = next_node++;
        rot_node[ n ] = r;
        char str[256];
        snprintf( str, sizeof( str ), "%lld,%f,%f,%f\n", r, p.x(), p.y(), p.z() );
        new_nodes += "** " + std::to_string( r ) + ": rotations of node " + std::to_string( n ) + "\n";
        new_nodes += str;

        // A constrained rotation stays constrained.
        auto bc = node_bcs.find( n );
        if ( bc != node_bcs.end() )
        {
            for ( int k = 3; k < 6; k++ )
            {
                if ( bc->second.CheckBit( k ) )
                {
                    new_bcs += std::to_string( r ) + "," + std::to_string( k - 2 ) + "," + std::to_string( k - 2 ) + "\n";
                }
            }
        }
        return r;
    };

    for ( const ConnBlock &block : m_ConnPlan )
    {
        string label = block.m_Label;
        std::transform( label.begin(), label.end(), label.begin(), ::toupper );
        string out = "** " + label + " " + block.m_Name + "\n";

        if ( block.m_Legacy )
        {
            // The original connection, written as it always was.
            for ( const ConnElem &e : block.m_Elems )
            {
                for ( int d : DOFDigits( e.m_DOF, 1, 6 ) )
                {
                    char str[256];
                    snprintf( str, sizeof( str ), "%d,%d,%f,%d,%d,%f\n", (int)e.m_Nodes[0], d, 1.0, (int)e.m_Ref, d, -1.0 );
                    out += "*EQUATION\n2\n";
                    out += str;
                }
            }
            out += "\n";
            fputs( out.c_str(), fp );
            continue;
        }

        vector < string > notes = block.m_Notes;
        new_nodes.clear();
        new_bcs.clear();
        string body;

        for ( const ConnGrid &g : block.m_Grids )
        {
            char str[256];
            snprintf( str, sizeof( str ), "%lld,%f,%f,%f\n", g.m_ID, g.m_Pnt.x(), g.m_Pnt.y(), g.m_Pnt.z() );
            new_nodes += str;
        }

        for ( const ConnElem &e : block.m_Elems )
        {
            if ( e.m_Type == ConnElem::RBE3 )
            {
                // Least squares, as NASTRAN's RBE3: the reference motion that best fits the independents' translations.
                vector < int > comps = DOFDigits( e.m_DOF, 1, 3 );
                if ( DOFDigits( e.m_DOF, 4, 6 ).size() > 0 )
                {
                    notes.push_back( "CalculiX: RBE3 " + std::to_string( e.m_EID ) + " uses its independents' translations only." );
                }

                double a[6][6] = {};
                for ( size_t i = 0; i < e.m_Nodes.size(); i++ )
                {
                    for ( int c : comps )
                    {
                        double row[6];
                        RigidRow( c - 1, e.m_Pnts[i] - e.m_RefPnt, row );
                        for ( int j = 0; j < 6; j++ )
                        {
                            for ( int k = 0; k < 6; k++ )
                            {
                                a[j][k] += row[j] * row[k];
                            }
                        }
                    }
                }

                if ( !Invert6( a ) )
                {
                    // Too few independents, or all in a line: the average translation, and no rotations.
                    notes.push_back( "CalculiX: RBE3 " + std::to_string( e.m_EID ) + " can't fix its reference rotations.  Written as the average translation." );
                    for ( int c : comps )
                    {
                        vector < CcxTerm > terms( 1, { e.m_Ref, c, 1.0 } );
                        for ( long long int n : e.m_Nodes )
                        {
                            terms.push_back( { n, c, -1.0 / e.m_Nodes.size() } );
                        }
                        AppendCcxEquation( body, terms );
                    }
                    continue;
                }

                bool any_rot = e.m_RefC.find_first_of( "456" ) != string::npos;
                long long int rot = any_rot ? rotation_of( e.m_Ref, e.m_RefPnt ) : -1;
                if ( any_rot && rot < 0 )
                {
                    notes.push_back( "CalculiX: RBE3 " + std::to_string( e.m_EID ) + " reference node " + std::to_string( e.m_Ref ) +
                                     " is a shell or beam node, whose rotations CalculiX equations can't reach.  Translations only." );
                }

                for ( int k = 0; k < 6; k++ )
                {
                    if ( k >= 3 && rot < 0 )
                    {
                        break;
                    }
                    if ( e.m_RefC.find( (char)( '1' + k ) ) == string::npos )
                    {
                        continue;
                    }
                    vector < CcxTerm > terms( 1, { k < 3 ? e.m_Ref : rot, k % 3 + 1, 1.0 } );
                    vector < double > coefs;
                    double cmax = 0;
                    for ( size_t i = 0; i < e.m_Nodes.size(); i++ )
                    {
                        for ( int c : comps )
                        {
                            double row[6];
                            RigidRow( c - 1, e.m_Pnts[i] - e.m_RefPnt, row );
                            double g = 0;
                            for ( int j = 0; j < 6; j++ )
                            {
                                g += a[k][j] * row[j];
                            }
                            coefs.push_back( g );
                            cmax = std::max( cmax, std::abs( g ) );
                        }
                    }
                    size_t ic = 0;
                    for ( size_t i = 0; i < e.m_Nodes.size(); i++ )
                    {
                        for ( int c : comps )
                        {
                            double g = coefs[ ic++ ];
                            if ( std::abs( g ) > 1.0e-9 * cmax )
                            {
                                terms.push_back( { e.m_Nodes[i], c, -g } );
                            }
                        }
                    }
                    if ( terms.size() > 1 )
                    {
                        AppendCcxEquation( body, terms );
                    }
                }
            }
            else if ( e.m_Type == ConnElem::RBE2 )
            {
                // Each dependent follows the independent rigidly.
                long long int rot = rotation_of( e.m_Ref, e.m_RefPnt );
                vector < int > trans = DOFDigits( e.m_DOF, 1, 3 );
                if ( DOFDigits( e.m_DOF, 4, 6 ).size() > 0 )
                {
                    notes.push_back( "CalculiX: RBE2 " + std::to_string( e.m_EID ) + " ties its dependents' translations only." );
                }
                if ( rot < 0 )
                {
                    notes.push_back( "CalculiX: RBE2 " + std::to_string( e.m_EID ) + " independent node " + std::to_string( e.m_Ref ) +
                                     " is a shell or beam node, whose rotations CalculiX equations can't reach.  Dependents follow its translations only." );
                }
                for ( size_t i = 0; i < e.m_Nodes.size(); i++ )
                {
                    for ( int c : trans )
                    {
                        double row[6];
                        RigidRow( c - 1, e.m_Pnts[i] - e.m_RefPnt, row );
                        vector < CcxTerm > terms( 1, { e.m_Nodes[i], c, 1.0 } );
                        terms.push_back( { e.m_Ref, c, -1.0 } );
                        for ( int k = 3; k < 6 && rot >= 0; k++ )
                        {
                            if ( row[k] != 0 )
                            {
                                terms.push_back( { rot, k - 2, -row[k] } );
                            }
                        }
                        AppendCcxEquation( body, terms );
                    }
                }
            }
            else if ( e.m_Type == ConnElem::CBUSH && e.m_PropIndex >= 0 && e.m_PropIndex < (int)m_SimplePropertyVec.size() )
            {
                const SimpleFeaProperty &prop = m_SimplePropertyVec[ e.m_PropIndex ];
                MarkPropMatUsed( e.m_PropIndex );

                long long int ends[2] = { e.m_Ref, e.m_Nodes[0] };
                vec3d pnts[2] = { e.m_RefPnt, e.m_Pnts[0] };
                long long int rots[2];
                bool any_rot_k = prop.m_BushK[3] != 0 || prop.m_BushK[4] != 0 || prop.m_BushK[5] != 0;
                for ( int s = 0; s < 2; s++ )
                {
                    rots[s] = any_rot_k ? rotation_of( ends[s], pnts[s] ) : -1;
                }
                if ( any_rot_k && ( rots[0] < 0 || rots[1] < 0 ) )
                {
                    notes.push_back( "CalculiX: CBUSH " + std::to_string( e.m_EID ) + " joins a shell or beam node, whose rotations CalculiX can't reach.  Rotational stiffness left out." );
                }
                for ( int k = 0; k < 6; k++ )
                {
                    if ( prop.m_BushB[k] != 0 || prop.m_BushGE[k] != 0 )
                    {
                        notes.push_back( "CalculiX: CBUSH " + std::to_string( e.m_EID ) + " damping (B, GE) is not written." );
                        break;
                    }
                }

                // The DOFs each spring joins: the nodes themselves in global axes, or new nodes whose displacements
                // are the components in the element's axes.
                long long int tnode[2] = { ends[0], ends[1] };
                long long int rnode[2] = { rots[0], rots[1] };
                if ( !e.m_CID0 )
                {
                    vec3d x = pnts[1] - pnts[0];
                    x.normalize();
                    vec3d z = cross( x, e.m_Orient );
                    z.normalize();
                    vec3d y = cross( z, x );
                    vec3d axes[3] = { x, y, z };

                    for ( int s = 0; s < 2; s++ )
                    {
                        for ( int kind = 0; kind < 2; kind++ )
                        {
                            long long int src = kind == 0 ? ends[s] : rots[s];
                            if ( src < 0 )
                            {
                                continue;
                            }
                            long long int loc = next_node++;
                            char str[256];
                            snprintf( str, sizeof( str ), "%lld,%f,%f,%f\n", loc, pnts[s].x(), pnts[s].y(), pnts[s].z() );
                            new_nodes += "** " + std::to_string( loc ) + ": " + ( kind == 0 ? "translations" : "rotations" ) + " of node " +
                                         std::to_string( ends[s] ) + " in CBUSH " + std::to_string( e.m_EID ) + " axes\n";
                            new_nodes += str;
                            for ( int l = 0; l < 3; l++ )
                            {
                                vector < CcxTerm > terms( 1, { loc, l + 1, 1.0 } );
                                for ( int j = 0; j < 3; j++ )
                                {
                                    if ( std::abs( axes[l][j] ) > 1.0e-12 )
                                    {
                                        terms.push_back( { src, j + 1, -axes[l][j] } );
                                    }
                                }
                                AppendCcxEquation( body, terms );
                            }
                            ( kind == 0 ? tnode[s] : rnode[s] ) = loc;
                        }
                    }
                }

                for ( int k = 0; k < 6; k++ )
                {
                    if ( prop.m_BushK[k] == 0 )
                    {
                        continue;
                    }
                    long long int na = k < 3 ? tnode[0] : rnode[0];
                    long long int nb = k < 3 ? tnode[1] : rnode[1];
                    if ( na < 0 || nb < 0 )
                    {
                        continue;
                    }
                    string elset = "ECBUSH" + std::to_string( e.m_EID ) + "_K" + std::to_string( k + 1 );
                    body += "*ELEMENT, TYPE=SPRING2, ELSET=" + elset + "\n";
                    body += std::to_string( next_elem++ ) + "," + std::to_string( na ) + "," + std::to_string( nb ) + "\n";
                    body += "*SPRING, ELSET=" + elset + "\n";
                    body += std::to_string( k % 3 + 1 ) + "," + std::to_string( k % 3 + 1 ) + "\n";
                    body += CcxReal( prop.m_BushK[k] ) + "\n";
                }
            }
        }

        for ( const string &note : notes )
        {
            out += "**   " + note + "\n";
        }
        if ( !new_nodes.empty() )
        {
            out += "*NODE\n" + new_nodes;
        }
        if ( !new_bcs.empty() )
        {
            out += "*BOUNDARY\n" + new_bcs;
        }
        out += body;
        out += "\n";
        fputs( out.c_str(), fp );
    }
}

void FeaMeshMgrSingleton::WriteNASTRANProperties( FILE* bdf_fp )
{
    if ( bdf_fp )
    {
        //==== Properties ====//
        fprintf( bdf_fp, "\n" );
        fprintf( bdf_fp, "$Properties\n" );

        // Bush properties first.  A line with a blank first field continues the card before it, and the blank
        // line ahead of the materials would read as a PBUSH continuation without its K, B or GE flag.
        const vector < SimpleFeaMaterial > &mats = FeaMeshMgr.GetSimpleMaterialVec();
        for ( int pass = 0; pass < 2; pass++ )
        {
            for ( unsigned int i = 0; i < FeaMeshMgr.GetSimplePropertyVec().size(); i++ )
            {
                const SimpleFeaProperty &prop = FeaMeshMgr.GetSimplePropertyVec()[i];
                if ( ( prop.m_FeaPropertyType == vsp::FEA_BUSH ) != ( pass == 0 ) )
                {
                    continue;
                }
                const int imat = prop.GetSimpFeaMatIndex();
                const SimpleFeaMaterial *mat = ( imat >= 0 && imat < (int)mats.size() ) ? &mats[imat] : nullptr;
                prop.WriteNASTRAN( bdf_fp, i + 1, mat, (int)mats.size(), m_LaminateOmitMID4 );
            }
        }
    }
}

void FeaMeshMgrSingleton::WriteNASTRANMaterials( FILE* bdf_fp )
{
    if ( bdf_fp )
    {
        //==== Materials ====//
        fprintf( bdf_fp, "\n" );
        fprintf( bdf_fp, "$Materials\n" );

        const vector < SimpleFeaMaterial > &mats = FeaMeshMgr.GetSimpleMaterialVec();
        for ( unsigned int i = 0; i < mats.size(); i++ )
        {
            mats[i].WriteNASTRAN( bdf_fp, i + 1, (int)mats.size(), m_LaminateOmitMID4 );

            if ( mats[i].m_Used && mats[i].m_FeaMaterialType == vsp::FEA_LAMINATE )
            {
                if ( !mats[i].m_LaminateShell.IsValid() )
                {
                    addOutputText( "Warning: laminate '" + mats[i].GetName() + "' has a layer without a material or stiffness.  "
                                   "Written to NASTRAN as one averaged material, so its bending stiffness is wrong.\n" );
                }
                else if ( mats[i].m_LaminateShell.IsCoupled() && m_LaminateOmitMID4 )
                {
                    addOutputText( "Warning: laminate '" + mats[i].GetName() + "' is unsymmetric.  Written to NASTRAN without "
                                   "its membrane-bending coupling (MID4), with reduced bending stiffness.\n" );
                }
            }
        }
    }
}

void FeaMeshMgrSingleton::ModifyConnDO( FeaConnection* conn, vector < DrawObj* > connDO )
{
    if ( conn && connDO.size() == 2 && connDO[0]->m_PntVec.size() == 2 && connDO[1]->m_PntVec.size() == 2 )
    {
        FeaMesh *startmesh = GetMeshPtr( conn->m_StartStructID );

        if ( startmesh )
        {
            FixPoint *fxpt = startmesh->GetFixPointByID( conn->m_StartFixPtID );

            if ( fxpt )
            {
                int npt = fxpt->m_Pnt.size();
                int indx = conn->m_StartFixPtSurfIndex();

                if ( indx >= 0 && indx < npt && npt > 0 )
                {
                    connDO[ 0 ]->m_PntVec[ 0 ] = fxpt->m_Pnt[ indx ] / startmesh->m_LenScale;
                    connDO[ 1 ]->m_PntVec[ 0 ] = fxpt->m_Pnt[ indx ] / startmesh->m_LenScale;
                    connDO[ 0 ]->m_GeomChanged = true;
                    connDO[ 1 ]->m_GeomChanged = true;
                }
            }
        }

        FeaMesh *endmesh = GetMeshPtr( conn->m_EndStructID );

        if ( endmesh )
        {
            FixPoint *fxpt = endmesh->GetFixPointByID( conn->m_EndFixPtID );

            if ( fxpt )
            {
                int npt = fxpt->m_Pnt.size();
                int indx = conn->m_EndFixPtSurfIndex();

                if ( indx >= 0 && indx < npt )
                {
                    connDO[0]->m_PntVec[1] = fxpt->m_Pnt[ indx ] / endmesh->m_LenScale;
                    connDO[1]->m_PntVec[1] = fxpt->m_Pnt[ indx ] / endmesh->m_LenScale;
                    connDO[ 0 ]->m_GeomChanged = true;
                    connDO[ 1 ]->m_GeomChanged = true;
                }
            }
        }
    }
}

void FeaMeshMgrSingleton::LoadConnectionDrawObjs( FeaAssembly* fea_assembly, vector < DrawObj* > &draw_obj_vec )
{
    if ( !fea_assembly || GetFeaMeshInProgress() )
    {
        return;
    }

    // What the plan depends on: the meshes, each connection's settings and points, and the properties.
    string key;
    bool any_mesh = false;
    vector < FeaMesh* > meshes;
    for ( const string &sid : fea_assembly->m_StructIDVec )
    {
        FeaMesh* mesh = GetMeshPtr( sid );
        if ( mesh && mesh->m_MeshReady )
        {
            any_mesh = true;
            meshes.push_back( mesh );
            char buf[128];
            snprintf( buf, sizeof( buf ), "%p:%llu:%llu;", ( void* )mesh, ( unsigned long long )mesh->m_NumNodes, ( unsigned long long )mesh->m_NumEls );
            key += sid + buf;
        }
        else
        {
            key += sid + ":-;";
        }
    }

    if ( !any_mesh )
    {
        if ( !m_LoadAttachNotes.empty() )
        {
            m_LoadAttachNotes.clear();
            m_ConnDrawBuildCnt++;
        }
        return;
    }

    for ( FeaConnection* conn : fea_assembly->m_ConnectionVec )
    {
        if ( conn )
        {
            key += conn->GetID() + ":" + conn->ParmValueKey() + ":" + conn->m_StartStructID + conn->m_StartFixPtID + ":" +
                   conn->m_BushPropertyID + ";";
            for ( const FeaConnPoint &pt : conn->GetConnectedPts() )
            {
                key += pt.m_StructID + pt.m_FixPtID + ":" + std::to_string( pt.m_SurfIndex ) + ",";
            }
        }
    }
    for ( FeaLoadAttach* la : fea_assembly->m_LoadAttachVec )
    {
        if ( la )
        {
            key += la->GetID() + ":" + la->GetName() + ":" + la->ParmValueKey() + ":" + la->m_NameFilter + ":" + la->m_GenGeomID + ":" +
                   la->m_GenPrefix + ":";
            for ( const FeaConnPoint &pt : la->m_Points )
            {
                key += pt.m_StructID + pt.m_FixPtID + ":" + std::to_string( pt.m_SurfIndex ) + ",";
            }
            for ( const string &pid : la->m_PropertyIDVec )
            {
                key += pid + ",";
            }
            key += ";";
        }
    }
    for ( FeaProperty* prop : StructureMgr.GetFeaPropertyVec() )
    {
        if ( prop )
        {
            key += prop->GetID() + ":" + std::to_string( prop->m_FeaPropertyType() ) + ",";
        }
    }

    if ( key != m_ConnDrawKey )
    {
        m_ConnDrawKey = key;

        for ( int i = 0; i < CONN_DO_NUM; i++ )
        {
            m_ConnElemDO[i].m_PntVec.clear();
            m_ConnElemDO[i].m_Screen = DrawObj::VSP_MAIN_SCREEN;
            m_ConnElemDO[i].m_GeomID = fea_assembly->GetID() + "_ConnElem" + std::to_string( i );
            m_ConnElemDO[i].m_GeomChanged = true;
        }
        m_ConnElemDO[ CONN_DO_RBE2 ].m_Type = DrawObj::VSP_LINES;
        m_ConnElemDO[ CONN_DO_RBE2 ].m_LineWidth = 2.0;
        m_ConnElemDO[ CONN_DO_RBE2 ].m_LineColor = vec3d( 1.0, 0.0, 1.0 );
        m_ConnElemDO[ CONN_DO_RBE3 ].m_Type = DrawObj::VSP_LINES;
        m_ConnElemDO[ CONN_DO_RBE3 ].m_LineWidth = 2.0;
        m_ConnElemDO[ CONN_DO_RBE3 ].m_LineColor = vec3d( 0.0, 0.7, 0.0 );
        m_ConnElemDO[ CONN_DO_CBUSH ].m_Type = DrawObj::VSP_LINES;
        m_ConnElemDO[ CONN_DO_CBUSH ].m_LineWidth = 3.0;
        m_ConnElemDO[ CONN_DO_CBUSH ].m_LineColor = vec3d( 0.0, 0.0, 1.0 );
        m_ConnElemDO[ CONN_DO_BUSH_RING ].m_Type = DrawObj::VSP_POINTS;
        m_ConnElemDO[ CONN_DO_BUSH_RING ].m_PointSize = 16.0;
        m_ConnElemDO[ CONN_DO_BUSH_RING ].m_PointColor = vec3d( 1.0, 0.85, 0.0 );
        m_ConnElemDO[ CONN_DO_BUSH_DOT ].m_Type = DrawObj::VSP_POINTS;
        m_ConnElemDO[ CONN_DO_BUSH_DOT ].m_PointSize = 8.0;
        m_ConnElemDO[ CONN_DO_BUSH_DOT ].m_PointColor = vec3d( 0.0, 0.0, 1.0 );

        // Node numbers only need to tell the structures' nodes apart here, so offset each mesh by the ones before it,
        // and put back the export's offsets afterwards.
        vector < unsigned long long int > saved( meshes.size() );
        unsigned long long int noffset = 0;
        for ( size_t i = 0; i < meshes.size(); i++ )
        {
            saved[i] = meshes[i]->m_StructSettings.m_NodeOffset;
            meshes[i]->m_StructSettings.m_NodeOffset = noffset;
            noffset += meshes[i]->m_NumNodes + meshes[i]->m_NumEls + 1;
        }

        TransferPropMatData();
        BuildConnectionPlan( fea_assembly, ( long long int )noffset, true );

        for ( size_t i = 0; i < meshes.size(); i++ )
        {
            meshes[i]->m_StructSettings.m_NodeOffset = saved[i];
        }

        double lenscale = meshes[0]->m_LenScale;
        if ( lenscale <= 0 )
        {
            lenscale = 1.0;
        }

        m_ConnDrawBuildCnt++;
        m_LoadAttachNotes.clear();
        for ( const ConnBlock &block : m_ConnPlan )
        {
            if ( !block.m_SourceID.empty() )
            {
                m_LoadAttachNotes[ block.m_SourceID ] = block.m_Notes;
            }

            for ( const ConnElem &e : block.m_Elems )
            {
                vec3d a = e.m_RefPnt / lenscale;
                if ( e.m_Type == ConnElem::CBUSH )
                {
                    for ( const vec3d &pb : e.m_Pnts )
                    {
                        vec3d b = pb / lenscale;
                        if ( dist( e.m_RefPnt, pb ) <= 1.0e-6 )
                        {
                            m_ConnElemDO[ CONN_DO_BUSH_RING ].m_PntVec.push_back( a );
                            m_ConnElemDO[ CONN_DO_BUSH_DOT ].m_PntVec.push_back( a );
                        }
                        else
                        {
                            m_ConnElemDO[ CONN_DO_CBUSH ].m_PntVec.push_back( a );
                            m_ConnElemDO[ CONN_DO_CBUSH ].m_PntVec.push_back( b );
                        }
                    }
                }
                else
                {
                    int ido = e.m_Type == ConnElem::RBE2 ? CONN_DO_RBE2 : CONN_DO_RBE3;
                    for ( const vec3d &pb : e.m_Pnts )
                    {
                        m_ConnElemDO[ ido ].m_PntVec.push_back( a );
                        m_ConnElemDO[ ido ].m_PntVec.push_back( pb / lenscale );
                    }
                }
            }
        }
        m_ConnPlan.clear();
    }

    // The ring first, so the dot draws over it.
    for ( int i = 0; i < CONN_DO_NUM; i++ )
    {
        m_ConnElemDO[i].m_Visible = m_AssemblySettings.m_DrawConnElemFlag && !m_ConnElemDO[i].m_PntVec.empty();
        draw_obj_vec.push_back( &m_ConnElemDO[i] );
    }
}
