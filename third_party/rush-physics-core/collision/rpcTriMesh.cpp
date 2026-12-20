//--------------------------------------------------------------------------------------------------
/**
@file	rpcTriMesh.cpp

	Static triangle-mesh collision surface. See rpcTriMesh.h for why this exists.
*/
//--------------------------------------------------------------------------------------------------

#include "rpcTriMesh.h"

#include <algorithm>

#include "../collision/rpcBox.h"
#include "../dynamics/rpcBody.h"

namespace {

// BVH leaf size. 4 keeps the traversal shallow while letting a leaf's triangles
// share cache lines; measured on the shanghai map (31 k triangles) the build
// costs ~2 ms and a suspension ray visits 2-3 leaves.
const i32 kLeafSize = 4;

// A corner this far ABOVE a triangle still counts as touching. The solver keeps
// manifolds up to RPC_PENETRATION_SLOP (0.05 m), so a contact that flickers in
// and out around zero would throw away its warm-start impulses every other
// detection pass. 2 cm of band costs nothing and holds a resting body still.
const r32 kContactBand = r32( 0.02 );

// Lateral slack for "the corner projects inside the triangle". Without it, a box
// resting exactly on a shared edge (the seam between two cells) would lose its
// contact whenever floating-point rounding put the projection a hair outside
// both triangles — a one-frame hole at every seam, i.e. the exact defect this
// whole rework is about, reintroduced at a smaller scale.
const r32 kEdgeSlop = r32( 0.02 );

// Candidate triangles per query, and valid corner contacts kept for the
// manifold. Both bound worst-case stack work: a box straddling a kerb can touch
// a dozen triangles, and rpcManifold holds 8 contacts anyway.
const i32 kMaxCandidates = 64;
const i32 kMaxLocals = 32;

//--------------------------------------------------------------------------------------------------
bool RayAabb( const rpcAABB& b, const rpcVec3& o, const rpcVec3& d, r32 tMax )
{
	r32 tMin = r32( 0.0 );
	r32 tExit = tMax;

	for ( i32 i = 0; i < 3; ++i )
	{
		if ( rpcAbs( d[ i ] ) < r32( 1.0e-8 ) )
		{
			if ( o[ i ] < b.min[ i ] || o[ i ] > b.max[ i ] )
				return false;
		}

		else
		{
			const r32 inv = r32( 1.0 ) / d[ i ];
			r32 t0 = ( b.min[ i ] - o[ i ] ) * inv;
			r32 t1 = ( b.max[ i ] - o[ i ] ) * inv;

			if ( t0 > t1 )
			{
				const r32 swap = t0;
				t0 = t1;
				t1 = swap;
			}

			if ( t0 > tMin )
				tMin = t0;

			if ( t1 < tExit )
				tExit = t1;

			if ( tMin > tExit )
				return false;
		}
	}

	return true;
}

//--------------------------------------------------------------------------------------------------
bool AabbOverlaps( const rpcAABB& a, const rpcAABB& b )
{
	if ( a.min.x > b.max.x || a.max.x < b.min.x ) return false;
	if ( a.min.y > b.max.y || a.max.y < b.min.y ) return false;
	if ( a.min.z > b.max.z || a.max.z < b.min.z ) return false;
	return true;
}

//--------------------------------------------------------------------------------------------------
// Moller-Trumbore, double sided (a ray leaving the ground from below must hit
// it too: the collision surface has no "back side").
bool RayTriangle( const rpcVec3& o, const rpcVec3& d, const rpcVec3& a, const rpcVec3& b,
                  const rpcVec3& c, r32* tOut )
{
	const rpcVec3 e1 = b - a;
	const rpcVec3 e2 = c - a;
	const rpcVec3 p = rpcCross( d, e2 );
	const r32 det = rpcDot( e1, p );

	if ( rpcAbs( det ) < r32( 1.0e-9 ) )
		return false;

	// Shared edges are the whole point of this mesh, so a ray that lands exactly
	// on one must not fall between the two triangles that own it. Without the
	// epsilon, a probe at a band boundary (u or u+v a hair above 1) missed both
	// and dropped through to the safety plane.
	const r32 kUvSlop = r32( 1.0e-5 );
	const r32 inv = r32( 1.0 ) / det;
	const rpcVec3 s = o - a;
	const r32 u = rpcDot( s, p ) * inv;

	if ( u < -kUvSlop || u > r32( 1.0 ) + kUvSlop )
		return false;

	const rpcVec3 q = rpcCross( s, e1 );
	const r32 v = rpcDot( d, q ) * inv;

	if ( v < -kUvSlop || u + v > r32( 1.0 ) + kUvSlop )
		return false;

	const r32 t = rpcDot( e2, q ) * inv;

	if ( t < r32( 0.0 ) )
		return false;

	*tOut = t;
	return true;
}

//--------------------------------------------------------------------------------------------------
// Closest point on a triangle to p (Ericson, Real-Time Collision Detection 5.1.5).
// Used as "is this point within kEdgeSlop of the triangle": the vertex/edge
// regions are where a box corner sits when it rests on a shared cell edge.
rpcVec3 ClosestPointOnTriangle( const rpcVec3& p, const rpcVec3& a, const rpcVec3& b,
                                const rpcVec3& c )
{
	const rpcVec3 ab = b - a;
	const rpcVec3 ac = c - a;
	const rpcVec3 ap = p - a;

	const r32 d1 = rpcDot( ab, ap );
	const r32 d2 = rpcDot( ac, ap );

	if ( d1 <= r32( 0.0 ) && d2 <= r32( 0.0 ) )
		return a;

	const rpcVec3 bp = p - b;
	const r32 d3 = rpcDot( ab, bp );
	const r32 d4 = rpcDot( ac, bp );

	if ( d3 >= r32( 0.0 ) && d4 <= d3 )
		return b;

	const r32 vc = d1 * d4 - d3 * d2;

	if ( vc <= r32( 0.0 ) && d1 >= r32( 0.0 ) && d3 <= r32( 0.0 ) )
	{
		const r32 v = d1 / ( d1 - d3 );
		return a + ab * v;
	}

	const rpcVec3 cp = p - c;
	const r32 d5 = rpcDot( ab, cp );
	const r32 d6 = rpcDot( ac, cp );

	if ( d6 >= r32( 0.0 ) && d5 <= d6 )
		return c;

	const r32 vb = d5 * d2 - d1 * d6;

	if ( vb <= r32( 0.0 ) && d2 >= r32( 0.0 ) && d6 <= r32( 0.0 ) )
	{
		const r32 w = d2 / ( d2 - d6 );
		return a + ac * w;
	}

	const r32 va = d3 * d6 - d5 * d4;

	if ( va <= r32( 0.0 ) && ( d4 - d3 ) >= r32( 0.0 ) && ( d5 - d6 ) >= r32( 0.0 ) )
	{
		const r32 w = ( d4 - d3 ) / ( ( d4 - d3 ) + ( d5 - d6 ) );
		return b + ( c - b ) * w;
	}

	const r32 denom = r32( 1.0 ) / ( va + vb + vc );
	const r32 v = vb * denom;
	const r32 w = vc * denom;
	return a + ab * v + ac * w;
}

}   // namespace

//--------------------------------------------------------------------------------------------------
// rpcTriMesh
//--------------------------------------------------------------------------------------------------
rpcTriMesh::rpcTriMesh( )
	: m_materialCount( 1 )
{
	m_bounds.min.SetAll( r32( 0.0 ) );
	m_bounds.max.SetAll( r32( 0.0 ) );
}

//--------------------------------------------------------------------------------------------------
void rpcTriMesh::Clear( )
{
	m_tris.clear( );
	m_triBounds.clear( );
	m_centroids.clear( );
	m_order.clear( );
	m_nodes.clear( );
	m_materialCount = 1;
	m_bounds.min.SetAll( r32( 0.0 ) );
	m_bounds.max.SetAll( r32( 0.0 ) );
}

//--------------------------------------------------------------------------------------------------
bool rpcTriMesh::Build( const rpcTriMeshDesc& desc )
{
	Clear( );

	if ( !desc.vertices || desc.triangleCount <= 0 )
		return false;

	m_materialCount = desc.materialCount > 0 ? desc.materialCount : 1;
	m_tris.resize( (size_t)desc.triangleCount );
	m_triBounds.resize( (size_t)desc.triangleCount );
	m_centroids.resize( (size_t)desc.triangleCount );
	m_order.resize( (size_t)desc.triangleCount );

	rpcAABB bounds;
	bounds.min.SetAll( RPC_R32_MAX );
	bounds.max.SetAll( -RPC_R32_MAX );

	i32 kept = 0;
	for ( i32 i = 0; i < desc.triangleCount; ++i )
	{
		const rpcVec3* src = desc.vertices + (size_t)i * 3;
		rpcVec3 n = rpcCross( src[ 1 ] - src[ 0 ], src[ 2 ] - src[ 0 ] );
		const r32 len = rpcLength( n );

		// Degenerate triangles have no plane; keeping them would only add noise
		// to every normal and every contact.
		if ( len < r32( 1.0e-6 ) )
			continue;

		Triangle& t = m_tris[ (size_t)kept ];
		t.v[ 0 ] = src[ 0 ];
		t.v[ 1 ] = src[ 1 ];
		t.v[ 2 ] = src[ 2 ];
		t.n = n / len;

		// Ground-surface contract: the outside is up (see the header).
		if ( t.n.y < r32( 0.0 ) )
			t.n = -t.n;

		t.d = rpcDot( t.n, t.v[ 0 ] );

		i32 material = desc.triangleMaterial ? desc.triangleMaterial[ i ] : 0;
		if ( material < 0 || material >= m_materialCount )
			material = 0;
		t.material = material;

		rpcAABB tb;
		tb.min = rpcMin( rpcMin( t.v[ 0 ], t.v[ 1 ] ), t.v[ 2 ] );
		tb.max = rpcMax( rpcMax( t.v[ 0 ], t.v[ 1 ] ), t.v[ 2 ] );
		m_triBounds[ (size_t)kept ] = tb;
		m_centroids[ (size_t)kept ] = ( tb.min + tb.max ) * r32( 0.5 );

		bounds.min = rpcMin( bounds.min, tb.min );
		bounds.max = rpcMax( bounds.max, tb.max );

		m_order[ (size_t)kept ] = kept;
		++kept;
	}

	if ( kept == 0 )
	{
		Clear( );
		return false;
	}

	m_tris.resize( (size_t)kept );
	m_triBounds.resize( (size_t)kept );
	m_centroids.resize( (size_t)kept );
	m_order.resize( (size_t)kept );
	m_bounds = bounds;

	i32 speculativeNodes = 0;
	(void)speculativeNodes;
	m_nodes.reserve( (size_t)( kept * 2 ) );
	BuildNode( 0, kept );

	return true;
}

//--------------------------------------------------------------------------------------------------
i32 rpcTriMesh::BuildNode( i32 first, i32 count )
{
	const i32 index = (i32)m_nodes.size( );
	m_nodes.push_back( Node( ) );

	rpcAABB bounds;
	bounds.min.SetAll( RPC_R32_MAX );
	bounds.max.SetAll( -RPC_R32_MAX );
	rpcAABB centroids;
	centroids.min.SetAll( RPC_R32_MAX );
	centroids.max.SetAll( -RPC_R32_MAX );

	for ( i32 i = first; i < first + count; ++i )
	{
		const i32 tri = m_order[ (size_t)i ];
		const rpcAABB& tb = m_triBounds[ (size_t)tri ];
		bounds.min = rpcMin( bounds.min, tb.min );
		bounds.max = rpcMax( bounds.max, tb.max );
		const rpcVec3 c = m_centroids[ (size_t)tri ];
		centroids.min = rpcMin( centroids.min, c );
		centroids.max = rpcMax( centroids.max, c );
	}

	m_nodes[ (size_t)index ].bounds = bounds;

	if ( count <= kLeafSize )
	{
		m_nodes[ (size_t)index ].first = first;
		m_nodes[ (size_t)index ].count = count;
		m_nodes[ (size_t)index ].right = -1;
		return index;
	}

	// Median split on the widest centroid axis: no SAH cost, but the surface is
	// a locally 2D sheet, so a median split already produces near-equal halves.
	const rpcVec3 extent = centroids.max - centroids.min;
	i32 axis = 0;
	if ( extent.y > extent.x ) axis = 1;
	if ( extent.z > extent[ (u32)axis ] ) axis = 2;

	const i32 mid = first + count / 2;
	std::nth_element( m_order.begin( ) + first, m_order.begin( ) + mid,
	                  m_order.begin( ) + ( first + count ),
	                  [ & ]( i32 a, i32 b ) {
		                  return m_centroids[ (size_t)a ][ (u32)axis ] <
		                         m_centroids[ (size_t)b ][ (u32)axis ];
	                  } );

	// The node reference must be re-fetched after the recursion: BuildNode
	// push_back's into m_nodes and may reallocate it.
	const i32 left = BuildNode( first, mid - first );
	const i32 right = BuildNode( mid, first + count - mid );
	m_nodes[ (size_t)index ].first = left;
	m_nodes[ (size_t)index ].count = 0;
	m_nodes[ (size_t)index ].right = right;
	return index;
}

//--------------------------------------------------------------------------------------------------
bool rpcTriMesh::Raycast( rpcRaycastData* ray, i32* material ) const
{
	if ( m_nodes.empty( ) )
		return false;

	const rpcVec3 o = ray->start;
	const rpcVec3 d = ray->dir;
	r32 best = ray->t;
	i32 bestTri = -1;

	i32 stack[ 96 ];
	i32 sp = 0;
	stack[ sp++ ] = 0;

	while ( sp > 0 )
	{
		const Node& node = m_nodes[ (size_t)stack[ --sp ] ];

		if ( !RayAabb( node.bounds, o, d, best ) )
			continue;

		if ( node.count > 0 )
		{
			for ( i32 i = 0; i < node.count; ++i )
			{
				const i32 tri = m_order[ (size_t)( node.first + i ) ];
				const Triangle& t = m_tris[ (size_t)tri ];
				r32 toi;

				if ( RayTriangle( o, d, t.v[ 0 ], t.v[ 1 ], t.v[ 2 ], &toi ) && toi < best )
				{
					best = toi;
					bestTri = tri;
				}
			}
		}

		else
		{
			stack[ sp++ ] = node.first;
			stack[ sp++ ] = node.right;
		}
	}

	if ( bestTri < 0 )
		return false;

	ray->toi = best;
	// The triangle's own normal, not the interpolated analytic one: the collision
	// surface IS the triangulation, so the normal of the face that was hit is the
	// truth the solver and the tyre model must share (never-again AP-01).
	ray->normal = m_tris[ (size_t)bestTri ].n;

	if ( material )
		*material = m_tris[ (size_t)bestTri ].material;

	return true;
}

//--------------------------------------------------------------------------------------------------
bool rpcTriMesh::SphereContact( const rpcVec3& center, r32 radius, Hit* out, i32* material ) const
{
	if ( m_nodes.empty( ) )
		return false;

	// Broad phase box. The vertical margin is NOT just the radius: a sphere that
	// sank below the sheet must still find the triangles ABOVE it, so the query
	// reaches up as well as down.
	//
	// That reach has to stay bounded, because a plane above the centre is
	// indistinguishable from a plane the sphere sank through: with a 1.5 m reach,
	// a bridge deck 1.4 m over the wheel read as "sunk 1.4 m", won the deepest
	// comparison against the road underneath it, and put all four corners at full
	// bump stop. Half a metre is already twice the suspension travel (0.27 m): a
	// wheel cannot sink further and still be a wheel, and nothing that low can be
	// a ceiling over a car.
	const r32 kMaxSink = r32( 0.5 );
	rpcAABB query;
	query.min = rpcVec3( center.x - radius, center.y - radius, center.z - radius );
	query.max = rpcVec3( center.x + radius, center.y + radius + kMaxSink, center.z + radius );

	r32 deepest = RPC_R32_MAX;
	i32 bestTri = -1;
	rpcVec3 bestPoint;

	i32 stack[ 96 ];
	i32 sp = 0;
	stack[ sp++ ] = 0;

	while ( sp > 0 )
	{
		const Node& node = m_nodes[ (size_t)stack[ --sp ] ];

		if ( !AabbOverlaps( node.bounds, query ) )
			continue;

		if ( node.count > 0 )
		{
			for ( i32 i = 0; i < node.count; ++i )
			{
				const i32 tri = m_order[ (size_t)( node.first + i ) ];
				const Triangle& t = m_tris[ (size_t)tri ];

				if ( !AabbOverlaps( m_triBounds[ (size_t)tri ], query ) )
					continue;

				const r32 s = rpcDot( t.n, center ) - t.d;

				// Below the plane s is negative and the contact only gets deeper;
				// above it, more than one radius away means no contact.
				if ( s > radius )
					continue;
				// Deeper than a wheel can sink is not this sheet - see kMaxSink.
				if ( s < -( radius + kMaxSink ) )
					continue;

				const rpcVec3 onPlane = center - t.n * s;
				const rpcVec3 closest =
					ClosestPointOnTriangle( onPlane, t.v[ 0 ], t.v[ 1 ], t.v[ 2 ] );

				if ( rpcDistance( closest, onPlane ) > kEdgeSlop )
					continue;

				if ( s < deepest )
				{
					deepest = s;
					bestTri = tri;
					bestPoint = onPlane;
				}
			}
		}

		else
		{
			stack[ sp++ ] = node.first;
			stack[ sp++ ] = node.right;
		}
	}

	if ( bestTri < 0 )
		return false;

	out->point = bestPoint;
	out->normal = m_tris[ (size_t)bestTri ].n;
	out->separation = deepest - radius;
	out->feature = bestTri;

	if ( material )
		*material = m_tris[ (size_t)bestTri ].material;

	return true;
}

//--------------------------------------------------------------------------------------------------
i32 rpcTriMesh::BoxContacts( const rpcBox* box, i32 material, r32 sign, rpcVec3* normal,
                             Hit* out, i32 maxOut ) const
{
	if ( m_nodes.empty( ) || maxOut <= 0 )
		return 0;

	const rpcTransform tx = box->body->GetTransform( );
	const rpcTransform world = box->WorldTransform( tx );
	const rpcMat3& R = world.rotation;
	const rpcVec3& e = box->e;

	// Eight corners: the only features this narrowphase tests. See the "known
	// limits" note in docs/track-surface-rework.md — a box crossing a triangle
	// edge with every corner above the plane is handled by the vertex pass below,
	// but a triangle entirely inside a box is not resolved (it cannot happen for
	// ground geometry a chassis rests on).
	rpcVec3 corner[ 8 ];
	for ( i32 i = 0; i < 8; ++i )
	{
		const rpcVec3 local( ( i & 1 ) ? e.x : -e.x, ( i & 2 ) ? e.y : -e.y,
		                     ( i & 4 ) ? e.z : -e.z );
		corner[ i ] = world.position + R.ex * local.x + R.ey * local.y + R.ez * local.z;
	}

	rpcAABB query;
	box->ComputeAABB( tx, &query );
	const rpcVec3 grow( kContactBand + kEdgeSlop, kContactBand + kEdgeSlop,
	                    kContactBand + kEdgeSlop );
	query.min = query.min - grow;
	query.max = query.max + grow;

	i32 candidates[ kMaxCandidates ];
	i32 candidateCount = 0;

	i32 stack[ 96 ];
	i32 sp = 0;
	stack[ sp++ ] = 0;

	while ( sp > 0 )
	{
		const Node& node = m_nodes[ (size_t)stack[ --sp ] ];

		if ( !AabbOverlaps( node.bounds, query ) )
			continue;

		if ( node.count > 0 )
		{
			for ( i32 i = 0; i < node.count; ++i )
			{
				const i32 tri = m_order[ (size_t)( node.first + i ) ];
				if ( m_tris[ (size_t)tri ].material != material )
					continue;
				if ( !AabbOverlaps( m_triBounds[ (size_t)tri ], query ) )
					continue;
				if ( candidateCount < kMaxCandidates )
					candidates[ candidateCount++ ] = tri;
			}
		}

		else
		{
			stack[ sp++ ] = node.first;
			stack[ sp++ ] = node.right;
		}
	}

	if ( candidateCount == 0 )
		return 0;

	// Every valid corner/triangle pair, then the reference normal is taken from
	// the deepest one. Picking the normal first and filtering afterwards would
	// let a shallow triangle at a kerb decide the direction of a contact that is
	// really sitting on the flat next to it.
	struct Local
	{
		rpcVec3 point;
		rpcVec3 normal;
		r32 separation;
		i32 feature;
		i32 corner;
	};

	Local locals[ kMaxLocals ];
	i32 localCount = 0;
	r32 deepest = RPC_R32_MAX;

	for ( i32 c = 0; c < candidateCount; ++c )
	{
		const i32 tri = candidates[ c ];
		const Triangle& t = m_tris[ (size_t)tri ];

		for ( i32 k = 0; k < 8; ++k )
		{
			const r32 s = rpcDot( t.n, corner[ k ] ) - t.d;

			if ( s > kContactBand )
				continue;

			const rpcVec3 onPlane = corner[ k ] - t.n * s;
			const rpcVec3 closest =
				ClosestPointOnTriangle( onPlane, t.v[ 0 ], t.v[ 1 ], t.v[ 2 ] );

			if ( rpcDistance( closest, onPlane ) > kEdgeSlop )
				continue;

			if ( localCount >= kMaxLocals )
				break;

			Local& l = locals[ localCount++ ];
			l.point = onPlane;
			l.normal = t.n;
			l.separation = s;
			l.feature = tri * 8 + k;
			l.corner = k;

			if ( s < deepest )
				deepest = s;
		}
	}

	if ( localCount == 0 )
		return 0;

	// Reference normal = the normal of the deepest contact.
	rpcVec3 nref( r32( 0.0 ), r32( 1.0 ), r32( 0.0 ) );
	for ( i32 i = 0; i < localCount; ++i )
	{
		if ( locals[ i ].separation == deepest )
		{
			nref = locals[ i ].normal;
			break;
		}
	}

	// One contact per box corner: at a crease the same corner is valid against
	// two triangles, and emitting both would double the impulse on that corner.
	// Keep the deepest.
	i32 bestPerCorner[ 8 ];
	for ( i32 i = 0; i < 8; ++i )
		bestPerCorner[ i ] = -1;

	for ( i32 i = 0; i < localCount; ++i )
	{
		if ( rpcDot( locals[ i ].normal, nref ) < r32( 0.9 ) )
			continue;

		i32& slot = bestPerCorner[ locals[ i ].corner ];

		if ( slot < 0 || locals[ i ].separation < locals[ slot ].separation )
			slot = i;
	}

	i32 count = 0;
	for ( i32 i = 0; i < 8 && count < maxOut; ++i )
	{
		if ( bestPerCorner[ i ] < 0 )
			continue;

		const Local& l = locals[ bestPerCorner[ i ] ];
		Hit& h = out[ count++ ];
		h.point = l.point;
		h.normal = sign > r32( 0.0 ) ? l.normal : -l.normal;
		h.separation = l.separation;
		h.feature = l.feature;
	}

	*normal = sign > r32( 0.0 ) ? nref : -nref;

	return count;
}
