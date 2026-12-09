import it.unibo.alchemist.CollektiveIncarnation
import it.unibo.alchemist.boundary.kotlindsl.simulation2D
import it.unibo.alchemist.model.environments.Continuous2DEnvironment
import it.unibo.alchemist.model.networks.ConnectWithinDistance
import it.unibo.alchemist.model.positions.Euclidean2DPosition
import it.unibo.collektive.alchemist.configureRun
import it.unibo.collektive.alchemist.moveTargetReaction
import it.unibo.collektive.alchemist.obstacle
import it.unibo.collektive.alchemist.robot
import it.unibo.collektive.alchemist.target

// Robots with different TargetID values split toward separate goals around an obstacle.
val incarnation = CollektiveIncarnation<Euclidean2DPosition>()
val entrypoint = "it.unibo.collektive.entrypoints.MultipleTargetsKt.multipleTargetEntrypoint"

simulation2D(incarnation) {
    val env = Continuous2DEnvironment(incarnation)
    configureRun(env)
    environment(env) {
        networkModel(ConnectWithinDistance(env, 10.0))
        moveTargetReaction(atTime = 80.0, x = 15.0, y = 0.0)
        moveTargetReaction(atTime = 140.0, x = 0.0, y = 17.0)
        deployments {
            robot(0.0, 1.0, entrypoint, targetId = 1, maxSpeed = 4.0)
            robot(27.0, 3.0, entrypoint, targetId = 1, maxSpeed = 4.0)
            robot(13.0, 0.0, entrypoint, targetId = 2, maxSpeed = 4.0)
            robot(20.0, 2.0, entrypoint, targetId = 2, maxSpeed = 4.0)
            target(20.0, 20.0, id = 1)
            target(0.0, 15.0, id = 2)
            obstacle(10.0, 10.0, radius = 3.0, margin = 2.0)
        }
    }
}
