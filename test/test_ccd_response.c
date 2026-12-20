// SPDX-License-Identifier: MIT
// Native controls for the CCD -> speculative-contact handoff.
#include <box3d/box3d.h>
#include <box3d/collision.h>
#include <box3d/math_functions.h>
#include <math.h>
#include <stdio.h>

static int run_case( int rate, int substeps, float radius, float speed, int kind, b3BodyType target_type, int workers,
					 float restitution, bool grazing, int geometry )
{
	b3WorldDef world_def = b3DefaultWorldDef();
	world_def.gravity = b3Vec3_zero;
	world_def.workerCount = workers;
	b3WorldId world = b3CreateWorld( &world_def );
	b3BodyDef target_def = b3DefaultBodyDef();
	target_def.type = target_type;
	target_def.position = (b3Pos){ 50, 40, 0 };
	if ( geometry == 2 )
		target_def.position = (b3Pos){ 30, 40, -20 };
	target_def.enableSleep = false;
	b3BodyId target = b3CreateBody( world, &target_def );
	b3Transform offset = b3Transform_identity;
	offset.p.y = -0.0125f;
	b3BoxHull plate = b3MakeTransformedBoxHull( 20, 0.0125f, 20, offset );
	b3ShapeDef shape_def = b3DefaultShapeDef();
	shape_def.density = 50000;
	shape_def.baseMaterial.friction = 0;
	shape_def.baseMaterial.restitution = restitution;
	b3MeshData* mesh = NULL;
	b3HeightFieldData* height_field = NULL;
	if ( geometry == 1 )
	{
		b3Vec3 vertices[] = { { -20, 0, -20 }, { -20, 0, 20 }, { 20, 0, -20 }, { 20, 0, 20 } };
		int32_t indices[] = { 0, 1, 2, 2, 1, 3 };
		b3MeshDef mesh_def = {
			.vertices = vertices, .indices = indices, .vertexCount = 4, .triangleCount = 2, .identifyEdges = true };
		mesh = b3CreateMesh( &mesh_def, NULL, 0 );
		b3CreateMeshShape( target, &shape_def, mesh, (b3Vec3){ 1, 1, 1 } );
	}
	else if ( geometry == 2 )
	{
		float heights[4] = { 0 };
		b3HeightFieldDef height_def = { .heights = heights,
										.scale = { 40, 1, 40 },
										.countX = 2,
										.countZ = 2,
										.globalMinimumHeight = -1,
										.globalMaximumHeight = 1 };
		height_field = b3CreateHeightField( &height_def );
		b3CreateHeightFieldShape( target, &shape_def, height_field );
	}
	else
	{
		b3CreateHullShape( target, &shape_def, &plate.base );
	}
	float support = kind == 2 ? 2 * radius : radius;
	b3BodyDef body_def = b3DefaultBodyDef();
	body_def.type = b3_dynamicBody;
	body_def.position = (b3Pos){ 49, 40 + ( grazing ? support + 0.01f : 2 ), 0 };
	body_def.enableSleep = false;
	body_def.isBullet = true;
	body_def.linearDamping = 0;
	body_def.fixedRotation = true;
	b3BodyId body = b3CreateBody( world, &body_def );
	shape_def.density = 1;
	if ( kind == 0 )
	{
		b3Sphere sphere = { .center = { 0, 0, 0 }, .radius = radius };
		b3CreateSphereShape( body, &shape_def, &sphere );
	}
	else if ( kind == 1 )
	{
		b3BoxHull cube = b3MakeCubeHull( radius );
		b3CreateHullShape( body, &shape_def, &cube.base );
	}
	else
	{
		b3Capsule capsule = { .center1 = { 0, -radius, 0 }, .center2 = { 0, radius, 0 }, .radius = radius };
		b3CreateCapsuleShape( body, &shape_def, &capsule );
	}
	float dt = 1.0f / rate;
	b3World_Step( world, dt, substeps );
	b3World_Step( world, dt, substeps );
	float target_speed = target_type == b3_kinematicBody ? 0.5f : 0;
	b3Body_SetLinearVelocity( target, (b3Vec3){ 0, target_speed, 0 } );
	b3Body_SetLinearVelocity( body, (b3Vec3){ 0.1f * speed, grazing ? 0 : -speed, 0 } );
	int failed = 0;
	float min_y = 10, max_rebound = 0;
	for ( int tick = 0; tick < 8; ++tick )
	{
		b3World_Step( world, dt, substeps );
		b3Pos position = b3Body_GetPosition( body );
		b3Pos target_position = b3Body_GetPosition( target );
		b3Vec3 velocity = b3Body_GetLinearVelocity( body );
		float y = (float)( position.y - target_position.y );
		min_y = fminf( min_y, y );
		max_rebound = fmaxf( max_rebound, velocity.y - target_speed );
		failed |= !isfinite( y ) || !isfinite( velocity.x ) || !isfinite( velocity.y ) || y < support - 0.003f;
	}
	b3Vec3 velocity = b3Body_GetLinearVelocity( body );
	float expected_tangent = 0.1f * speed;
	if ( !grazing && speed * sqrtf( 1.01f ) > 400 )
	{
		expected_tangent = 400 * 0.1f / sqrtf( 1.01f );
	}
	failed |= fabsf( velocity.x - expected_tangent ) > 0.05f;
	if ( grazing )
	{
		failed |= fabsf( min_y - support - 0.01f ) > 0.0001f || fabsf( velocity.y ) > 0.001f;
	}
	else if ( restitution == 0 )
	{
		failed |= min_y > support + 0.006f || fabsf( velocity.y - target_speed ) > 1.0f;
	}
	else
	{
		failed |= max_rebound < 0.45f * fminf( speed, 398.0f ) || max_rebound > 0.55f * fminf( speed, 398.0f );
	}
	if ( failed )
	{
		printf( "FAIL rate=%d substeps=%d radius=%g speed=%g kind=%d target=%d geometry=%d workers=%d bounce=%g "
				"grazing=%d min_y=%g vx=%g vy=%g rebound=%g\n",
				rate, substeps, (double)radius, (double)speed, kind, target_type, geometry, workers,
				(double)restitution, grazing, (double)min_y, (double)velocity.x, (double)velocity.y,
				(double)max_rebound );
	}
	b3DestroyWorld( world );
	if ( mesh )
		b3DestroyMesh( mesh );
	if ( height_field )
		b3DestroyHeightField( height_field );
	return failed;
}

// Sensor misses must not consume hit slots; every true shape pair must survive
// overflow, compound visitors and clipping by the final solid impact.
static int sensor_case( int workers, int count, int trueIndex, bool allTrue, bool wall, bool compound )
{
	b3WorldDef wd = b3DefaultWorldDef();
	wd.gravity = b3Vec3_zero;
	wd.workerCount = workers;
	wd.maximumLinearSpeed = 1000;
	b3WorldId world = b3CreateWorld( &wd );
	b3ShapeId sensors[24];
	b3ShapeDef sd = b3DefaultShapeDef();
	sd.isSensor = true;
	sd.enableSensorEvents = true;
	sd.filter.categoryBits = 2;
	sd.filter.maskBits = 1;
	b3Sphere small = { .radius = 0.05f };
	for ( int i = 0; i < count; ++i )
	{
		b3BodyDef bd = b3DefaultBodyDef();
		bd.type = b3_kinematicBody;
		bd.position = (b3Pos){ -2.0f + 4.0f * i / count, 0.45f, 0.45f };
		if ( allTrue || i == trueIndex )
			bd.position.y = bd.position.z = 0;
		if ( wall )
			bd.position.x = i < count / 2 ? -2.0f + 0.04f * i : 1.0f + 0.04f * i;
		b3BodyId sensorBody = b3CreateBody( world, &bd );
		sensors[i] = b3CreateSphereShape( sensorBody, &sd, &small );
		if ( i == trueIndex )
		{
			// A co-located visitor-only sensor must ignore the same fast crossing.
			b3Shape_SetSensorVisitorOnly( b3CreateSphereShape( sensorBody, &sd, &small ), true );
		}
	}
	sd.isSensor = false;
	sd.filter.categoryBits = 4;
	if ( wall )
	{
		b3BodyDef bd = b3DefaultBodyDef();
		b3BoxHull plate = b3MakeBoxHull( 0.05f, 2, 2 );
		b3CreateHullShape( b3CreateBody( world, &bd ), &sd, &plate.base );
	}
	b3BodyDef bd = b3DefaultBodyDef();
	bd.type = b3_dynamicBody;
	bd.isBullet = true;
	bd.enableSleep = false;
	bd.position = (b3Pos){ -4, 0, 0 };
	bd.linearVelocity = (b3Vec3){ 480, 0, 0 };
	b3BodyId body = b3CreateBody( world, &bd );
	sd.filter.categoryBits = 1;
	sd.filter.maskBits = 6;
	b3Sphere large = { .radius = 0.5f };
	b3CreateSphereShape( body, &sd, &large );
	if ( compound )
	{
		large.center.z = 0.1f;
		b3CreateSphereShape( body, &sd, &large );
	}
	b3World_Step( world, 1.0f / 60.0f, 4 );
	b3SensorEvents events = b3World_GetSensorEvents( world );
	int failed = 0;
	int expectedTotal = 0;
	for ( int i = 0; i < count; ++i )
	{
		int hits = 0;
		for ( int j = 0; j < events.beginCount; ++j )
			hits += B3_ID_EQUALS( events.beginEvents[j].sensorShapeId, sensors[i] );
		int expected = ( allTrue || i == trueIndex ) && ( !wall || i < count / 2 ) ? 1 + compound : 0;
		failed |= hits != expected;
		expectedTotal += expected;
	}
	failed |= events.beginCount != expectedTotal;
	failed |= wall ? b3Body_GetPosition( body ).x > -0.5f : fabsf( (float)b3Body_GetPosition( body ).x - 4.0f ) > 1e-4f;
	if ( failed )
		printf( "FAIL CCD sensors workers=%d count=%d true=%d all=%d wall=%d compound=%d events=%d\n",
				workers, count, trueIndex, allTrue, wall, compound, events.beginCount );
	b3DestroyWorld( world );
	return failed;
}

// A sweep can clip the pose after velocity integration. A balanced load
// must stay balanced and the next contact must see the clipped orientation.
static int clipped_state_case( bool bullet )
{
	b3WorldDef wd = b3DefaultWorldDef();
	wd.gravity = (b3Vec3){ 0, -10, 0 };
	wd.workerCount = 4;
	b3WorldId world = b3CreateWorld( &wd );
	b3BodyDef bd = b3DefaultBodyDef();
	b3BodyId wall = b3CreateBody( world, &bd );
	b3ShapeDef sd = b3DefaultShapeDef();
	b3BoxHull slab = b3MakeBoxHull( 0.0125f, 10, 10 );
	b3CreateHullShape( wall, &sd, &slab.base );

	bd.type = b3_dynamicBody;
	bd.position = (b3Pos){ -0.5f, 0, 0 };
	bd.isBullet = bullet;
	bd.linearVelocity = (b3Vec3){ 30, 0, 0 };
	bd.angularVelocity = (b3Vec3){ 0, 0, 36 };
	b3BodyId body = b3CreateBody( world, &bd );
	b3BoxHull box = b3MakeBoxHull( 0.4f, 0.1f, 0.1f );
	b3CreateHullShape( body, &sd, &box.base );
	b3Body_ApplyForceToCenter( body, (b3Vec3){ 0, 10 * b3Body_GetMass( body ), 0 }, true );
	b3World_Step( world, 1.0f / 60.0f, 4 );

	// The angular impulse API rotates through local space, independently
	// of the cached inverse inertia used for off-center impulses.
	float x = (float)b3Body_GetPosition( body ).x;
	float vy = b3Body_GetLinearVelocity( body ).y;
	b3Vec3 w = b3Body_GetAngularVelocity( body );
	b3Vec3 impulse = { 0.001f, 0, 0 };
	b3Vec3 expected = b3MulMV( b3Body_GetWorldInverseRotationalInertia( body ), impulse );
	b3Body_ApplyAngularImpulse( body, impulse, true );
	float error = b3Length( b3Sub( b3Sub( b3Body_GetAngularVelocity( body ), w ), expected ) );
	int failed = !( -0.49f < x && x < -0.40f && fabsf( vy ) < 1e-5f && error < 1e-4f );
	if ( failed )
		printf( "FAIL clipped state bullet=%d x=%g vy=%g inertia error=%g\n", bullet, (double)x, (double)vy, (double)error );
	b3DestroyWorld( world );
	return failed;
}

static bool filter_impact( b3ShapeId a, b3ShapeId b, b3Pos point, b3Vec3 normal, void* context )
{
	(void)a;
	(void)b;
	(void)point;
	(void)normal;
	return *(const bool*)context;
}

// Enabling events on a bullet is independent of installing the optional
// world callback. Only an explicit rejection should let it cross the plate.
static int pre_solve_case( bool install, bool accept )
{
	b3WorldDef wd = b3DefaultWorldDef();
	wd.gravity = b3Vec3_zero;
	b3WorldId world = b3CreateWorld( &wd );
	if ( install )
	{
		b3World_SetPreSolveCallback( world, filter_impact, &accept );
	}
	b3BodyDef bd = b3DefaultBodyDef();
	bd.position.y = -0.5f;
	b3ShapeDef sd = b3DefaultShapeDef();
	b3BoxHull plate = b3MakeBoxHull( 5.0f, 0.5f, 5.0f );
	b3CreateHullShape( b3CreateBody( world, &bd ), &sd, &plate.base );

	bd.type = b3_dynamicBody;
	bd.position.y = 2.0f;
	bd.isBullet = true;
	bd.linearVelocity.y = -180.0f;
	b3BodyId body = b3CreateBody( world, &bd );
	sd.enablePreSolveEvents = true;
	b3Sphere sphere = { b3Vec3_zero, 0.5f };
	b3CreateSphereShape( body, &sd, &sphere );
	b3World_Step( world, 1.0f / 60.0f, 4 );

	float y = (float)b3Body_GetPosition( body ).y;
	float expected = install && !accept ? -1.0f : 0.5f;
	int failed = !( fabsf( y - expected ) < 0.01f );
	if ( failed )
		printf( "FAIL pre-solve install=%d accept=%d y=%g\n", install, accept, (double)y );
	b3DestroyWorld( world );
	return failed;
}

int CCDResponseTest( void )
{
	int failures = 0, cases = 0;
	failures += pre_solve_case( false, false );
	failures += pre_solve_case( true, false );
	failures += pre_solve_case( true, true );
	cases += 3;
	failures += clipped_state_case( false );
	failures += clipped_state_case( true );
	cases += 2;
	const float radii[] = { 0.01f, 0.05f, 0.1f };
	const float speeds[] = { 100, 300, 600 };
	const int substeps[] = { 1, 4, 8 };
	for ( int rate = 30; rate <= 120; rate *= 2 )
	{
		for ( int r = 0; r < 3; ++r )
		{
			for ( int s = 0; s < 3; ++s )
			{
				for ( int n = 0; n < 3; ++n )
				{
					for ( int kind = 0; kind < 3; ++kind )
					{
						for ( int geometry = 0; geometry < 3; ++geometry )
						{
							failures += run_case( rate, substeps[n], radii[r], speeds[s], kind, b3_staticBody, 1, 0,
												  false, geometry );
							cases++;
						}
					}
				}
			}
		}
		for ( int kind = 0; kind < 3; ++kind )
		{
			for ( int target = b3_staticBody; target <= b3_dynamicBody; ++target )
			{
				failures += run_case( rate, 4, 0.01f, 300, kind, (b3BodyType)target, 4, 0, false, 0 );
				cases++;
			}
			failures += run_case( rate, 4, 0.01f, 300, kind, b3_staticBody, 1, 0.5f, false, 0 );
			failures += run_case( rate, 4, 0.01f, 300, kind, b3_staticBody, 1, 0, true, 0 );
			cases += 2;
		}
	}
	for ( int workers = 1; workers <= 4; workers += 3 )
	{
		for ( int index = -1; index < 12; ++index )
		{
			failures += sensor_case( workers, 12, index, false, false, false );
			cases++;
		}
		failures += sensor_case( workers, 24, 0, true, false, false );
		failures += sensor_case( workers, 24, 0, true, false, true );
		failures += sensor_case( workers, 24, 0, true, true, true );
		cases += 3;
	}
	printf( "Native CCD response/sensor controls: %d/%d passed\n", cases - failures, cases );
	return failures != 0;
}

#ifdef BOX3D_CCD_STANDALONE
int main( void )
{
	return CCDResponseTest();
}
#endif
