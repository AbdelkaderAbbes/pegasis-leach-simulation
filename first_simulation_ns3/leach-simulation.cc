#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/wifi-module.h"
#include "ns3/mobility-module.h"
#include "ns3/energy-module.h"
#include "ns3/applications-module.h"
#include <fstream>
#include <vector>
#include <random>
#include <algorithm>
#include <cmath>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("LeachSimulation");

// ======================== LEACH PROTOCOL CLASS ========================
class LeachEnergyProtocol : public Application
{
public:
    LeachEnergyProtocol() : m_running(false), m_roundNumber(0), m_nNodes(0) {}
    
    void Setup(NodeContainer nodes,
               NodeContainer bs,
               NetDeviceContainer devices,
               Ipv4InterfaceContainer interfaces,
               EnergySourceContainer energySources)
    {
        m_nodes = nodes;
        m_bsNode = bs.Get(0);
        m_interfaces = interfaces;
        m_energySources = energySources;
        m_nNodes = nodes.GetN();
        m_bsAddress = interfaces.GetAddress(m_nNodes);
        
        m_rng = std::mt19937(12345);
        m_intervalDist = std::uniform_real_distribution<double>(0.8, 1.5);
        m_packetsSent.resize(m_nNodes, 0);
        m_nodeActive.resize(m_nNodes, true);
        m_isClusterHead.resize(m_nNodes, false);
        m_clusterMembers.resize(m_nNodes);
    }

protected:
    virtual void StartApplication()
    {
        m_running = true;
        m_csvFile.open("leach-energy.csv");
        m_csvFile << "Time,Round,Node,RemainingEnergy,PacketsSent,IsClusterHead,IsActive,ActiveNodes\n";
        
        FormClusters();
        
        m_clusterEvent = Simulator::Schedule(Seconds(20.0), &LeachEnergyProtocol::FormClusters, this);
        Simulator::Schedule(Seconds(1.0), &LeachEnergyProtocol::SendPackets, this);
    }

    virtual void StopApplication()
    {
        m_running = false;
        if (m_clusterEvent.IsRunning()) Simulator::Cancel(m_clusterEvent);
        if (m_csvFile.is_open())
        {
            m_csvFile << "\n# Final Summary:\n";
            m_csvFile << "# Total Rounds: " << m_roundNumber << "\n";
            m_csvFile << "# Final Active Nodes: " << CountActiveNodes() << "\n";
            m_csvFile.close();
        }
        
        std::cout << "\n========== SIMULATION ENDED ==========\n";
        std::cout << "Protocol: LEACH\n";
        std::cout << "Total Rounds: " << m_roundNumber << "\n";
        std::cout << "Active Nodes Remaining: " << CountActiveNodes() << " / " << m_nNodes << "\n";
        std::cout << "Simulation stopped at: " << Simulator::Now().GetSeconds() << " seconds\n";
        std::cout << "======================================\n";
    }

private:
    void SendPackets()
    {
        if (!m_running) return;
        
        uint32_t activeNodes = CountActiveNodes();
        if (activeNodes < 2)
        {
            std::cout << "\n[TIME " << Simulator::Now().GetSeconds()
                      << "s] Network failed! Only " << activeNodes
                      << " node(s) remaining. Stopping simulation.\n";
            Simulator::Stop();
            return;
        }
        
        m_roundNumber++;
        
        // Print progress every 100 rounds
        if (m_roundNumber % 100 == 0)
        {
            double totalEnergy = 0;
            for (uint32_t i = 0; i < m_nNodes; ++i)
            {
                Ptr<BasicEnergySource> src = DynamicCast<BasicEnergySource>(m_energySources.Get(i));
                totalEnergy += src->GetRemainingEnergy();
            }
            std::cout << "[LEACH Round " << m_roundNumber << "] Total Energy: " 
                      << totalEnergy << " J | Active: " << activeNodes 
                      << "/" << m_nNodes << " | Time: " << Simulator::Now().GetSeconds() << "s\n";
        }
        
        // LEACH: Non-CH nodes send to their CH
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i] || m_isClusterHead[i]) continue;
            
            uint32_t myCH = FindMyClusterHead(i);
            if (myCH == m_nNodes) continue;
            
            Ptr<Socket> sock = Socket::CreateSocket(m_nodes.Get(i), TypeId::LookupByName("ns3::UdpSocketFactory"));
            InetSocketAddress remote(m_interfaces.GetAddress(myCH), 80);
            sock->Connect(remote);
            
            const uint32_t pktSize = 512;  // 512 bytes as specified
            Ptr<Packet> packet = Create<Packet>(pktSize);
            sock->Send(packet);
            sock->Close();
            
            m_packetsSent[i]++;
        }
        
        // Cluster heads send aggregated data to BS
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i] || !m_isClusterHead[i]) continue;
            
            Ptr<Socket> sock = Socket::CreateSocket(m_nodes.Get(i), TypeId::LookupByName("ns3::UdpSocketFactory"));
            InetSocketAddress remote(m_bsAddress, 80);
            sock->Connect(remote);
            
            const uint32_t pktSize = 512;  // 512 bytes as specified
            Ptr<Packet> packet = Create<Packet>(pktSize);
            sock->Send(packet);
            sock->Close();
            
            m_packetsSent[i]++;
        }
        
        // Log energy
        activeNodes = CountActiveNodes();
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            Ptr<BasicEnergySource> source = DynamicCast<BasicEnergySource>(m_energySources.Get(i));
            double remainingEnergy = source->GetRemainingEnergy();
            
            if (remainingEnergy <= 0.01 && m_nodeActive[i])
            {
                m_nodeActive[i] = false;
                std::cout << "[TIME " << Simulator::Now().GetSeconds()
                          << "s] ⚠️  Node " << i << " DEPLETED (was CH: "
                          << (m_isClusterHead[i] ? "YES" : "NO") << ")\n";
                activeNodes--;
            }
            
            m_csvFile << Simulator::Now().GetSeconds() << ","
                      << m_roundNumber << ","
                      << i << ","
                      << remainingEnergy << ","
                      << m_packetsSent[i] << ","
                      << (m_isClusterHead[i] ? 1 : 0) << ","
                      << (m_nodeActive[i] ? 1 : 0) << ","
                      << activeNodes << "\n";
        }
        
        double interval = m_intervalDist(m_rng);
        Simulator::Schedule(Seconds(interval), &LeachEnergyProtocol::SendPackets, this);
    }

    void FormClusters()
    {
        if (!m_running) return;
        
        // Reset cluster heads
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            m_isClusterHead[i] = false;
            m_clusterMembers[i].clear();
        }
        
        // Select cluster heads (5% probability, energy-based)
        std::vector<uint32_t> clusterHeads;
        double threshold = 0.05; // 5% of nodes become CHs
        
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i]) continue;
            
            Ptr<BasicEnergySource> energy = DynamicCast<BasicEnergySource>(m_energySources.Get(i));
            double energyFactor = energy->GetRemainingEnergy() / 2.0;
            
            std::uniform_real_distribution<double> dist(0.0, 1.0);
            if (dist(m_rng) < threshold * energyFactor)
            {
                m_isClusterHead[i] = true;
                clusterHeads.push_back(i);
            }
        }
        
        // Ensure at least one cluster head
        if (clusterHeads.empty())
        {
            double maxEnergy = 0.0;
            uint32_t bestNode = 0;
            for (uint32_t i = 0; i < m_nNodes; ++i)
            {
                if (!m_nodeActive[i]) continue;
                Ptr<BasicEnergySource> energy = DynamicCast<BasicEnergySource>(m_energySources.Get(i));
                if (energy->GetRemainingEnergy() > maxEnergy)
                {
                    maxEnergy = energy->GetRemainingEnergy();
                    bestNode = i;
                }
            }
            m_isClusterHead[bestNode] = true;
            clusterHeads.push_back(bestNode);
        }
        
        // Assign non-CH nodes to nearest CH
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (!m_nodeActive[i] || m_isClusterHead[i]) continue;
            
            double minDist = std::numeric_limits<double>::max();
            uint32_t nearestCH = clusterHeads[0];
            Vector nodePos = m_nodes.Get(i)->GetObject<MobilityModel>()->GetPosition();
            
            for (uint32_t ch : clusterHeads)
            {
                Vector chPos = m_nodes.Get(ch)->GetObject<MobilityModel>()->GetPosition();
                double dist = CalculateDistance(nodePos, chPos);
                if (dist < minDist)
                {
                    minDist = dist;
                    nearestCH = ch;
                }
            }
            
            m_clusterMembers[nearestCH].push_back(i);
        }
        
        std::cout << "[TIME " << Simulator::Now().GetSeconds()
                  << "s] 🔄 LEACH: Formed " << clusterHeads.size()
                  << " clusters\n";
        
        m_clusterEvent = Simulator::Schedule(Seconds(20.0), &LeachEnergyProtocol::FormClusters, this);
    }

    uint32_t FindMyClusterHead(uint32_t nodeId)
    {
        for (uint32_t ch = 0; ch < m_nNodes; ++ch)
        {
            if (!m_isClusterHead[ch]) continue;
            for (uint32_t member : m_clusterMembers[ch])
            {
                if (member == nodeId) return ch;
            }
        }
        return m_nNodes;
    }

    uint32_t CountActiveNodes()
    {
        uint32_t count = 0;
        for (uint32_t i = 0; i < m_nNodes; ++i)
        {
            if (m_nodeActive[i]) count++;
        }
        return count;
    }

private:
    NodeContainer m_nodes;
    Ptr<Node> m_bsNode;
    Ipv4InterfaceContainer m_interfaces;
    EnergySourceContainer m_energySources;
    uint32_t m_roundNumber;
    uint32_t m_nNodes;
    Ipv4Address m_bsAddress;
    bool m_running;
    EventId m_clusterEvent;
    std::ofstream m_csvFile;
    std::vector<uint32_t> m_packetsSent;
    std::vector<bool> m_nodeActive;
    std::vector<bool> m_isClusterHead;
    std::vector<std::vector<uint32_t>> m_clusterMembers;
    std::mt19937 m_rng;
    std::uniform_real_distribution<double> m_intervalDist;
};

// ======================== MAIN SIMULATION ========================
int main(int argc, char *argv[])
{
    LogComponentEnable("LeachSimulation", LOG_LEVEL_INFO);
    
    CommandLine cmd;
    cmd.Parse(argc, argv);
    
    std::cout << "\n========== LEACH SIMULATION ==========\n";
    std::cout << "Number of Nodes: 100\n";
    std::cout << "Simulation Area: 500m × 500m\n";
    std::cout << "Transmission Range: 50m\n";
    std::cout << "Initial Energy per Node: 2J\n";
    std::cout << "Data Packet Size: 512 bytes\n";
    std::cout << "Protocol: LEACH (Cluster-based)\n";
    std::cout << "========================================\n\n";
    
    // Create 100 sensor nodes
    NodeContainer nodes;
    nodes.Create(100);
    
    // Create base station
    NodeContainer bs;
    bs.Create(1);
    
    NodeContainer allNodes;
    allNodes.Add(nodes);
    allNodes.Add(bs);
    
    // Mobility: Random positions in 500x500m area
    MobilityHelper mobility;
    mobility.SetPositionAllocator("ns3::RandomRectanglePositionAllocator",
                                  "X", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=500.0]"),
                                  "Y", StringValue("ns3::UniformRandomVariable[Min=0.0|Max=500.0]"));
    mobility.SetMobilityModel("ns3::ConstantPositionMobilityModel");
    mobility.Install(nodes);
    
    // BS at center (250, 250)
    Ptr<ListPositionAllocator> positionAlloc = CreateObject<ListPositionAllocator>();
    positionAlloc->Add(Vector(250.0, 250.0, 0.0));
    mobility.SetPositionAllocator(positionAlloc);
    mobility.Install(bs);
    
    // WiFi setup for 50m transmission range
    WifiHelper wifi;
    wifi.SetRemoteStationManager(
        "ns3::ConstantRateWifiManager",
        "DataMode", StringValue("OfdmRate6Mbps"),
        "ControlMode", StringValue("OfdmRate6Mbps")
    );
    
    YansWifiPhyHelper wifiPhy;
    YansWifiChannelHelper wifiChannel;
    wifiChannel.SetPropagationDelay("ns3::ConstantSpeedPropagationDelayModel");
    wifiChannel.AddPropagationLoss("ns3::LogDistancePropagationLossModel",
                                   "Exponent", DoubleValue(3.0),
                                   "ReferenceDistance", DoubleValue(1.0),
                                   "ReferenceLoss", DoubleValue(46.6777));
    wifiPhy.SetChannel(wifiChannel.Create());
    
    // Adjusted for ~50m transmission range
    wifiPhy.Set("TxPowerStart", DoubleValue(10.0));  // 10 dBm
    wifiPhy.Set("TxPowerEnd", DoubleValue(10.0));
    wifiPhy.Set("RxSensitivity", DoubleValue(-85.0));
    
    WifiMacHelper wifiMac;
    wifiMac.SetType("ns3::AdhocWifiMac");
    
    NetDeviceContainer devices = wifi.Install(wifiPhy, wifiMac, allNodes);
    
    InternetStackHelper stack;
    stack.Install(allNodes);
    
    Ipv4AddressHelper address;
    address.SetBase("10.1.1.0", "255.255.255.0");
    Ipv4InterfaceContainer interfaces = address.Assign(devices);
    
    // Energy: 2J initial energy per node
    BasicEnergySourceHelper energySourceHelper;
    energySourceHelper.Set("BasicEnergySourceInitialEnergyJ", DoubleValue(2.0));
    EnergySourceContainer sources = energySourceHelper.Install(nodes);
    
    NetDeviceContainer sensorDevices;
    for (uint32_t i = 0; i < nodes.GetN(); ++i)
    {
        sensorDevices.Add(devices.Get(i));
    }
    
    // Radio energy model (realistic CC2420 sensor)
    WifiRadioEnergyModelHelper radioEnergyHelper;
    radioEnergyHelper.Set("TxCurrentA", DoubleValue(0.0174));      // 17.4 mA
    radioEnergyHelper.Set("RxCurrentA", DoubleValue(0.0197));      // 19.7 mA
    radioEnergyHelper.Set("IdleCurrentA", DoubleValue(0.000426));  // 0.426 mA
    DeviceEnergyModelContainer deviceModels = radioEnergyHelper.Install(sensorDevices, sources);
    
    // LEACH application
    Ptr<LeachEnergyProtocol> app = CreateObject<LeachEnergyProtocol>();
    app->Setup(nodes, bs, sensorDevices, interfaces, sources);
    nodes.Get(0)->AddApplication(app);
    app->SetStartTime(Seconds(1.0));
    app->SetStopTime(Seconds(50000.0));
    
    Simulator::Stop(Seconds(50000.0));
    
    std::cout << "Starting LEACH simulation...\n\n";
    
    Simulator::Run();
    Simulator::Destroy();
    
    std::cout << "\n✅ Results saved to: leach-energy.csv\n\n";
    
    return 0;
}