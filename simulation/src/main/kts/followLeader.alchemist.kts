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

// An elected leader follows the target, the other robots follow the leader.
val incarnation = CollektiveIncarnation<Euclidean2DPosition>()
val entrypoint = "it.unibo.collektive.entrypoints.FollowLeaderKt.followLeaderEntrypoint"

simulation2D(incarnation) {
    val env = Continuous2DEnvironment(incarnation)
    configureRun(env)
    environment(env) {
        networkModel(ConnectWithinDistance(env, 10.0))
        moveTargetReaction(atTime = 60.0, x = 15.0, y = 0.0)
        moveTargetReaction(atTime = 120.0, x = 0.0, y = 0.0)
        moveTargetReaction(atTime = 180.0, x = 0.0, y = 20.0)
        moveTargetReaction(atTime = 240.0, x = 20.0, y = 0.0)
        deployments {
            listOf(0.0 to 0.0, 7.0 to 0.0, 5.0 to -5.0, 0.0 to -7.0).forEach { (x, y) ->
                robot(x, y, entrypoint, targetId = 1, communicationDistance = 9.0)
            }
            target(20.0, 20.0, id = 1)
            obstacle(10.0, 10.0, radius = 3.0, margin = 2.0)
        }
    }
}
