# A fixed point at u = 0 on a spar of a symmetric wing sits on the symmetry plane, on the border
# the spar shares with its mirror image.  Each symmetric copy of the point looked for that second
# surface only among the patches of its own copy of the spar, so it was not found: the point was
# taken as interior to one half, an interior node of that half was dragged onto the centerline,
# and the shared border was never split there.  The spar then had centerline edges with elements
# on one side only, and a second, unconnected gridpoint at the same place.
#
# With the fix, both copies split the shared border at the point and share one node, written once.

import collections
import os
import re

import openvsp as vsp
import pytest


def _read_calculix( path ):
    nodes = {}
    elems = []
    fix_nodes = []
    mode = None
    for line in open( path ):
        l = line.strip()
        if not l or l.startswith( "**" ):
            continue
        if l.startswith( "*" ):
            u = l.upper()
            mode = None
            if u.startswith( "*NODE" ):
                mode = "FIX" if "FIXPT" in u else "N"
            elif u.startswith( "*ELEMENT" ) and "TYPE=MASS" not in u:
                m = re.search( r"ELSET=([^,\s]+)", l, re.I )
                mode = ( "E", m.group( 1 ) if m else "?" )
            continue
        v = [ x for x in l.split( "," ) if x.strip() ]
        if mode in ( "N", "FIX" ):
            nodes[ int( v[0] ) ] = tuple( float( x ) for x in v[1:4] )
            if mode == "FIX":
                fix_nodes.append( int( v[0] ) )
        elif isinstance( mode, tuple ) and len( v ) >= 4:
            elems.append( ( mode[1], [ int( x ) for x in v[1:] ] ) )
    return nodes, elems, fix_nodes


@pytest.mark.parametrize( "posu", [ 0.0, 0.1 ] )
def test_fix_point_on_symmetry_plane_shares_one_node( posu, tmp_path ):
    vsp.VSPRenew()
    wid = vsp.AddGeom( "WING" )   # XZ symmetry about the vehicle origin by default
    # No root cap, so the two halves of the skin and spar meet at y = 0 and share that border.
    vsp.SetParmVal( wid, "CapUMinOption", "EndCap", vsp.NO_END_CAP )
    vsp.Update()

    ind = vsp.AddFeaStruct( wid )
    sid = vsp.GetFeaStructID( wid, ind )
    vsp.SetFeaMeshVal( wid, ind, vsp.CFD_MAX_EDGE_LEN, 0.5 )
    vsp.SetFeaMeshVal( wid, ind, vsp.CFD_MIN_EDGE_LEN, 0.1 )
    vsp.SetFeaMeshStructIndex( ind )

    spar = vsp.AddFeaPart( wid, ind, vsp.FEA_POLY_SPAR )
    vsp.SetFeaPartName( spar, "FIXSPAR" )
    fp = vsp.AddFeaPart( wid, ind, vsp.FEA_FIX_POINT )
    vsp.SetFeaPartName( fp, "FIXPT" )
    vsp.SetFeaFixPointParentID( fp, spar )
    vsp.SetParmVal( vsp.FindParm( fp, "PosU", "FeaFixPoint" ), posu )
    vsp.SetParmVal( vsp.FindParm( fp, "PosW", "FeaFixPoint" ), 0.3 )
    vsp.SetParmVal( vsp.FindParm( fp, "FixPointMassFlag", "FeaFixPoint" ), 1 )
    vsp.SetParmVal( vsp.FindParm( fp, "FixPointMass_FEM", "FeaFixPoint" ), 3.0 )
    vsp.Update()

    inp = os.path.join( str( tmp_path ), "symm_fixpt.inp" )
    vsp.SetFeaMeshFileName( wid, ind, vsp.FEA_CALCULIX_FILE_NAME, inp )
    vsp.ComputeFeaMesh( sid, vsp.FEA_CALCULIX_FILE_NAME )

    nodes, elems, fix_nodes = _read_calculix( inp )
    tol = 1e-5

    # Every spar edge on y = 0 has spar elements on both sides of it.
    edges = collections.defaultdict( list )
    for es, ns in elems:
        if "FIXSPAR" not in es.upper() or len( ns ) < 3:
            continue
        k = 4 if len( ns ) in ( 4, 8 ) else 3
        corner = ns[:k]
        yc = sum( nodes[n][1] for n in corner ) / k
        for a, b in zip( corner, corner[1:] + corner[:1] ):
            edges[ frozenset( ( a, b ) ) ].append( yc )
    centerline = [ ( e, ys ) for e, ys in edges.items()
                   if all( abs( nodes[n][1] ) < tol for n in e ) ]
    assert centerline, "the spar has no edges on the symmetry plane"
    one_sided = [ e for e, ys in centerline if not ( any( y > tol for y in ys ) and any( y < -tol for y in ys ) ) ]
    assert one_sided == [], "spar centerline edges with elements on one side only: %d" % len( one_sided )

    # Each fixed gridpoint is used by the spar mesh, and none is written twice.
    assert len( fix_nodes ) == len( set( fix_nodes ) ), "a fixed gridpoint is written twice"
    used = { n for es, ns in elems for n in ns }
    assert all( n in used for n in fix_nodes ), "a fixed gridpoint is not connected to the mesh"
    if posu == 0.0:
        assert len( fix_nodes ) == 1, "the two copies on the symmetry plane should share one node"
    else:
        assert len( fix_nodes ) == 2

    # No two distinct nodes at the same place on the centerline.
    cl = [ p for p in nodes.values() if abs( p[1] ) < tol ]
    assert len( cl ) == len( set( tuple( round( c, 6 ) for c in p ) for p in cl ) ), \
        "coincident, unmerged nodes on the symmetry plane"

    vsp.VSPRenew()
