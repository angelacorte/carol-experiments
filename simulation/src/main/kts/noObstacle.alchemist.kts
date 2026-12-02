import it.unibo.alchemist.CollektiveIncarnation
import it.unibo.alchemist.boundary.kotlindsl.simulation2D
import it.unibo.alchemist.model.environments.Continuous2DEnvironment
import it.unibo.alchemist.model.networks.ConnectWithinDistance
import it.unibo.alchemist.model.positions.Euclidean2DPosition
import it.unibo.collektive.alchemist.configureRun
import it.unibo.collektive.alchemist.moveTargetReaction
import it.unibo.collektive.alchemist.robot
import it.unibo.collektive.alchemist.target

// Two robot groups track two different targets in free space.
val incarnation = CollektiveIncarnation<Euclidean2DPosition>()
val entrypoint = "it.unibo.collektive.entrypoints.NoObstacleKt.noObstacleEntrypoint"

simulation2D(incarnation) {
    val env = Continuous2DEnvironment(incarnation)
    configureRun(env)
    environment(env) {
        networkModel(ConnectWithinDistance(env, 10.0))
        moveTargetReaction(atTime = 40.0, x = 15.0, y = 0.0)
        moveTargetReaction(atTime = 90.0, x = 0.0, y = 15.0)
        deployments {
            robot(0.0, 0.0, entrypoint, targetId = 1)
            robot(7.0, 0.0, entrypoint, targetId = 1)
            robot(13.0, 0.0, entrypoint, targetId = 2)
            robot(20.0, 0.0, entrypoint, targetId = 2)
            target(20.0, 20.0, id = 1)
            target(0.0, 15.0, id = 2)
        }
    }
}
