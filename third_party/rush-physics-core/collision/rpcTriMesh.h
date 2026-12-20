//--------------------------------------------------------------------------------------------------
/**
@file	rpcTriMesh.h

	Static triangle-mesh collision surface (docs/track-surface-rework.md §3.2).

	Why a mesh and not a pile of boxes: a road surface built from oriented boxes
	can never be C0 with itself. A box top is a plane, a quad's four corners
	generally are not coplanar, so every box seam is a small height step no matter
	how finely it is subdivided — that is the "bump at every seam" defect the
	old merged-slab representation produced (never-again AP-02). Triangles that
	SHARE VERTICES have an exact zero height jump across the seam, which is the
	whole reason this class exists.

	The mesh is WORLD-SPACE geometry with a material index per triangle. It is
	not a shape hung on a body: the scene owns it, and each material gets one
	invisible "proxy" box so the existing broadphase / pair / constraint machinery
	keeps working unchanged. The proxies only route pairs and carry the material's
	friction / restitution / userData; the geometry always comes from the
	triangles.

	Orientation convention: every triangle normal is flipped to +y. This is a
	GROUND surface by contract (roads, aprons, grass), not a general closed mesh,
	so the outward side is known without relying on winding — winding is a render
	concern (back-face culling) and collision must not depend on it.
*/
//--------------------------------------------------------------------------------------------------

#ifndef RPCTRIMESH_H
#define RPCTRIMESH_H

#include <vector>

#include "../math/rpcMath.h"
#include "../common/rpcGeometry.h"

struct rpcBox;

//--------------------------------------------------------------------------------------------------
// rpcTriMeshDesc
//--------------------------------------------------------------------------------------------------
struct rpcTriMeshDesc
{
	rpcTriMeshDesc( )
		: vertices( NULL )
		, triangleCount( 0 )
		, triangleMaterial( NULL )
		, materialCount( 1 )
		, friction( NULL )
		, restitution( NULL )
		, userData( NULL )
	{
	}

	const rpcVec3* vertices;      // three per triangle, world space
	i32 triangleCount;
	const i32* triangleMaterial;  // per triangle; null or < 0 = material 0
	i32 materialCount;            // >= 1
	const r32* friction;          // per material (null = 0.4)
	const r32* restitution;       // per material (null = 0)
	void* const* userData;        // per material (null = no payload)
};

//--------------------------------------------------------------------------------------------------
// rpcTriMesh
//--------------------------------------------------------------------------------------------------
class rpcTriMesh
{
public:
	// One triangle's contribution to a manifold. `separation` follows the
	// narrowphase convention of rpcContact.h: NEGATIVE = overlapping.
	struct Hit
	{
		rpcVec3 point;
		rpcVec3 normal;   // the triangle's own normal (already flipped to +y)
		r32 separation;
		i32 feature;   // stable feature id for warm starting
	};

	rpcTriMesh( );

	// Copies the geometry and builds the BVH. Returns false for empty input
	// (the scene then has no mesh to query). Cost is O(n log n), once per map.
	bool Build( const rpcTriMeshDesc& desc );
	void Clear( );

	bool Empty( ) const { return m_nodes.empty( ); }
	const rpcAABB& Bounds( ) const { return m_bounds; }
	i32 MaterialCount( ) const { return m_materialCount; }
	i32 TriangleCount( ) const { return (i32)m_tris.size( ); }
	// BVH nodes (diagnostics: the build is the one thing a map load pays for).
	i32 NodeCount( ) const { return (i32)m_nodes.size( ); }

	// Closest ray hit. Mirrors rpcBox::Raycast: writes ray->toi and ray->normal,
	// returns false when nothing is closer than the ray's current t. `material`
	// receives the hit triangle's material so the caller can report the matching
	// proxy box (and therefore the right surface class and friction).
	bool Raycast( rpcRaycastData* ray, i32* material ) const;

	// Box vs mesh contacts for ONE material. `box` is the moving collider.
	// `sign` is +1 when the mesh proxy is the manifold's A side and -1 when it is
	// the B side; it flips the emitted normal so it always points from A to B.
	// `normal` receives the chosen reference normal; up to maxOut contacts are
	// returned sorted by depth (deepest first).
	i32 BoxContacts( const rpcBox* box, i32 material, r32 sign, rpcVec3* normal,
	                 Hit* out, i32 maxOut ) const;

	// Deepest contact of a SPHERE against any material (docs/... §3.4). `separation`
	// is the signed distance from the sphere's SURFACE to the triangle plane:
	// `dot(n, center) - planeDistance - radius`, so negative = penetrating and
	// |separation| is the penetration depth.
	//
	// Unlike a ray, a sphere whose center has dropped BELOW the triangle still
	// reports a contact, and a deeper burial only makes it deeper — the ground
	// contract is "under this sheet is solid", not "this sheet is a membrane".
	// Splitting "the query found nothing" from "the body is deep inside" is
	// exactly the mistake that let a bottomed-out car read as airborne.
	bool SphereContact( const rpcVec3& center, r32 radius, Hit* out, i32* material ) const;

private:
	struct Triangle
	{
		rpcVec3 v[ 3 ];
		rpcVec3 n;      // unit, flipped to +y
		r32 d;          // plane distance: rpcDot( n, v[ 0 ] )
		i32 material;
	};

	struct Node
	{
		rpcAABB bounds;
		i32 first;   // leaf: first index into m_order; inner: left child
		i32 count;   // leaf: triangle count; inner: 0
		i32 right;
	};

	i32 BuildNode( i32 first, i32 count );

	// Triangle indices in BVH leaf order (the BVH permutes this, not m_tris).
	std::vector<Triangle> m_tris;
	std::vector<rpcAABB> m_triBounds;
	std::vector<rpcVec3> m_centroids;
	std::vector<i32> m_order;
	std::vector<Node> m_nodes;
	rpcAABB m_bounds;
	i32 m_materialCount;
};

#endif // RPCTRIMESH_H
