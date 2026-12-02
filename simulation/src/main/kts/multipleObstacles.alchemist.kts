import it.unibo.alchemist.CollektiveIncarnation
import it.unibo.alchemist.boundary.kotlindsl.simulation2D
import it.unibo.alchemist.model.environments.Continuous2DEnvironment
import it.unibo.alchemist.model.networks.ConnectWithinDistance
import it.unibo.alchemist.model.positions.Euclidean2DPosition
import it.unibo.collektive.alchemist.configureRun
import it.unibo.collektive.alchemist.obstacle
import it.unibo.collektive.alchemist.robot
import it.unibo.collektive.alchemist.target

// All robots reach a static target through a passage between two obstacles.
val incarnation = CollektiveIncarnation<Euclidean2DPosition>()
val entrypoint = "it.unibo.collektive.entrypoints.MultipleObstaclesKt.multipleObstaclesEntrypoint"

simulation2D(incarnation) {
    val env = Continuous2DEnvironment(incarnation)
    configureRun(env)
    environment(env) {
        networkModel(ConnectWithinDistance(env, 10.0))
        deployments {
            listOf(0.0, 7.0, 13.0, 20.0).forEach { x ->
                robot(x, 0.0, entrypoint, targetId = 1, communicationDistance = 9.0)
            }
            target(20.0, 20.0, id = 1)
            obstacle(7.8, 15.0, radius = 3.01, margin = 2.0)
            obstacle(17.8, 15.0, radius = 3.01, margin = 2.0)
        }
    }
}
